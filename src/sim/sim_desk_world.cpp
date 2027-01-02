#include "luma/sim/sim_desk_world.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <utility>

#include "luma/algo/doa_yaw_mapper.hpp"
#include "luma/safety/safety_guard.hpp"

#ifdef LUMA_SIM_HAS_OPENCV
#include <opencv2/imgcodecs.hpp>
#endif

namespace luma::sim {

namespace {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kDegToRad = kPi / 180.0f;

struct BgrColor {
    uint8_t b = 0;
    uint8_t g = 0;
    uint8_t r = 0;
};

// Calibrated BGR colors whose OpenCV 8-bit HSV values sit dead-center inside BOTH
// global_profiles and wrist_profiles of DeskBottleDetectorConfig:
//   Orange: BGR(82, 151, 220) -> H=15 in [6..24], S=160 in [68..210], V=220 in [130..255]
//   Blue:   BGR(210, 183, 128) -> H=100 in [90..110], S=100 in [38..145], V=210 in [110..255]
constexpr BgrColor kBottleOrangeBgr{82U, 151U, 220U};
constexpr BgrColor kBottleBlueBgr{210U, 183U, 128U};

constexpr BgrColor kBackdropBgr{38U, 36U, 34U};
constexpr BgrColor kDeskSurfaceBgr{226U, 228U, 228U};
constexpr BgrColor kDeskGridBgr{208U, 210U, 210U};
constexpr BgrColor kSlotRingBgr{115U, 175U, 115U};
constexpr BgrColor kArmLinkBgr{72U, 74U, 76U};
constexpr BgrColor kArmJointBgr{148U, 150U, 152U};
constexpr BgrColor kHudBarBgr{26U, 24U, 22U};
constexpr BgrColor kHudTextBgr{236U, 238U, 238U};
constexpr BgrColor kHudAccentBgr{130U, 210U, 130U};

uint8_t clampByte(int v) noexcept {
    return static_cast<uint8_t>(std::max(0, std::min(255, v)));
}

BgrColor scaleColor(BgrColor c, float factor) noexcept {
    return BgrColor{
        clampByte(static_cast<int>(std::lround(static_cast<float>(c.b) * factor))),
        clampByte(static_cast<int>(std::lround(static_cast<float>(c.g) * factor))),
        clampByte(static_cast<int>(std::lround(static_cast<float>(c.r) * factor))),
    };
}

void setPixel(SimImageBgr& img, int x, int y, BgrColor c) noexcept {
    if (x < 0 || x >= img.width || y < 0 || y >= img.height) {
        return;
    }
    uint8_t* p = img.rowPtr(y) + static_cast<std::size_t>(x) * 3U;
    p[0] = c.b;
    p[1] = c.g;
    p[2] = c.r;
}

void fillRect(SimImageBgr& img, int x0, int y0, int w, int h, BgrColor c) noexcept {
    const int x1 = std::max(0, x0);
    const int y1 = std::max(0, y0);
    const int x2 = std::min(img.width, x0 + w);
    const int y2 = std::min(img.height, y0 + h);
    for (int y = y1; y < y2; ++y) {
        uint8_t* row = img.rowPtr(y);
        for (int x = x1; x < x2; ++x) {
            uint8_t* p = row + static_cast<std::size_t>(x) * 3U;
            p[0] = c.b;
            p[1] = c.g;
            p[2] = c.r;
        }
    }
}

void drawLine(SimImageBgr& img, int x0, int y0, int x1, int y1, BgrColor c, int thickness = 1) noexcept {
    int dx = std::abs(x1 - x0);
    int sx = (x0 < x1) ? 1 : -1;
    int dy = -std::abs(y1 - y0);
    int sy = (y0 < y1) ? 1 : -1;
    int err = dx + dy;
    const int half_t = std::max(0, thickness / 2);

    int cx = x0;
    int cy = y0;
    for (int guard = 0; guard < 4096; ++guard) {
        for (int ty = -half_t; ty <= half_t; ++ty) {
            for (int tx = -half_t; tx <= half_t; ++tx) {
                setPixel(img, cx + tx, cy + ty, c);
            }
        }
        if (cx == x1 && cy == y1) {
            break;
        }
        const int e2 = 2 * err;
        if (e2 >= dy) {
            err += dy;
            cx += sx;
        }
        if (e2 <= dx) {
            err += dx;
            cy += sy;
        }
    }
}

void drawCircleOutline(SimImageBgr& img, int cx, int cy, int radius, BgrColor c, int thickness = 2) noexcept {
    if (radius <= 0) {
        return;
    }
    const int r_in = std::max(0, radius - thickness);
    const int r_out = radius;
    const int r_in2 = r_in * r_in;
    const int r_out2 = r_out * r_out;
    const int x1 = std::max(0, cx - r_out);
    const int x2 = std::min(img.width - 1, cx + r_out);
    const int y1 = std::max(0, cy - r_out);
    const int y2 = std::min(img.height - 1, cy + r_out);

    for (int y = y1; y <= y2; ++y) {
        const int dy = y - cy;
        for (int x = x1; x <= x2; ++x) {
            const int dx = x - cx;
            const int d2 = dx * dx + dy * dy;
            if (d2 >= r_in2 && d2 <= r_out2) {
                setPixel(img, x, y, c);
            }
        }
    }
}

void fillShadedBottleRect(SimImageBgr& img,
                          int x0,
                          int y0,
                          int bw,
                          int bh,
                          BgrColor base_color,
                          int corner_r) noexcept {
    if (bw <= 0 || bh <= 0) {
        return;
    }
    const int x1 = std::max(0, x0);
    const int y1 = std::max(0, y0);
    const int x2 = std::min(img.width, x0 + bw);
    const int y2 = std::min(img.height, y0 + bh);
    const int cr = std::max(0, std::min(corner_r, std::min(bw, bh) / 2));
    const int cr2 = cr * cr;

    for (int y = y1; y < y2; ++y) {
        const int ly = y - y0;
        for (int x = x1; x < x2; ++x) {
            const int lx = x - x0;
            if (cr > 0) {
                int cdx = 0;
                int cdy = 0;
                if (lx < cr) {
                    cdx = cr - lx;
                } else if (lx >= bw - cr) {
                    cdx = lx - (bw - cr - 1);
                }
                if (ly < cr) {
                    cdy = cr - ly;
                } else if (ly >= bh - cr) {
                    cdy = ly - (bh - cr - 1);
                }
                if (cdx > 0 && cdy > 0 && (cdx * cdx + cdy * cdy) > cr2) {
                    continue;
                }
            }
            const float norm_x =
                (static_cast<float>(lx) + 0.5f) / static_cast<float>(std::max(1, bw)) * 2.0f - 1.0f;
            const float shade = 1.0f - 0.14f * (norm_x * norm_x);
            setPixel(img, x, y, scaleColor(base_color, shade));
        }
    }
}

void fillShadedEllipse(SimImageBgr& img,
                       float cx,
                       float cy,
                       float rx,
                       float ry,
                       BgrColor base_color) noexcept {
    if (rx <= 1.0f || ry <= 1.0f) {
        return;
    }
    const int x1 = std::max(0, static_cast<int>(std::floor(cx - rx)));
    const int x2 = std::min(img.width - 1, static_cast<int>(std::ceil(cx + rx)));
    const int y1 = std::max(0, static_cast<int>(std::floor(cy - ry)));
    const int y2 = std::min(img.height - 1, static_cast<int>(std::ceil(cy + ry)));

    for (int y = y1; y <= y2; ++y) {
        const float ny = (static_cast<float>(y) - cy) / ry;
        for (int x = x1; x <= x2; ++x) {
            const float nx = (static_cast<float>(x) - cx) / rx;
            const float r2 = nx * nx + ny * ny;
            if (r2 <= 1.0f) {
                const float shade = 1.0f - 0.14f * r2;
                setPixel(img, x, y, scaleColor(base_color, shade));
            }
        }
    }
}

// Compact 5x7 uppercase ASCII bitmap font for HUD telemetry rendering.
const uint8_t* glyph5x7(char ch) noexcept {
    static constexpr uint8_t kSpace[7] = {0, 0, 0, 0, 0, 0, 0};
    static constexpr uint8_t kDash[7] = {0, 0, 0, 0x1F, 0, 0, 0};
    static constexpr uint8_t kPlus[7] = {0, 0x04, 0x04, 0x1F, 0x04, 0x04, 0};
    static constexpr uint8_t kDot[7] = {0, 0, 0, 0, 0, 0x06, 0x06};
    static constexpr uint8_t kColon[7] = {0, 0x06, 0x06, 0, 0x06, 0x06, 0};
    static constexpr uint8_t kPipe[7] = {0x04, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04};
    static constexpr uint8_t kSlash[7] = {0x01, 0x02, 0x02, 0x04, 0x08, 0x08, 0x10};
    static constexpr uint8_t kPct[7] = {0x19, 0x19, 0x02, 0x04, 0x08, 0x13, 0x13};
    static constexpr uint8_t kEq[7] = {0, 0, 0x1F, 0, 0x1F, 0, 0};
    static constexpr uint8_t kLParen[7] = {0x02, 0x04, 0x08, 0x08, 0x08, 0x04, 0x02};
    static constexpr uint8_t kRParen[7] = {0x08, 0x04, 0x02, 0x02, 0x02, 0x04, 0x08};
    static constexpr uint8_t kUnder[7] = {0, 0, 0, 0, 0, 0, 0x1F};

    static constexpr uint8_t kDigits[10][7] = {
        {0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E},  // 0
        {0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E},  // 1
        {0x0E, 0x11, 0x01, 0x06, 0x08, 0x10, 0x1F},  // 2
        {0x1F, 0x02, 0x04, 0x02, 0x01, 0x11, 0x0E},  // 3
        {0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02},  // 4
        {0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E},  // 5
        {0x06, 0x08, 0x10, 0x1E, 0x11, 0x11, 0x0E},  // 6
        {0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08},  // 7
        {0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E},  // 8
        {0x0E, 0x11, 0x11, 0x0F, 0x01, 0x02, 0x0C},  // 9
    };

    static constexpr uint8_t kLetters[26][7] = {
        {0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11},  // A
        {0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E},  // B
        {0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E},  // C
        {0x1C, 0x12, 0x11, 0x11, 0x11, 0x12, 0x1C},  // D
        {0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F},  // E
        {0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10},  // F
        {0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0F},  // G
        {0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11},  // H
        {0x0E, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E},  // I
        {0x07, 0x02, 0x02, 0x02, 0x12, 0x12, 0x0C},  // J
        {0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11},  // K
        {0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F},  // L
        {0x11, 0x1B, 0x15, 0x15, 0x11, 0x11, 0x11},  // M
        {0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11},  // N
        {0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E},  // O
        {0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10},  // P
        {0x0E, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0D},  // Q
        {0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11},  // R
        {0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E},  // S
        {0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04},  // T
        {0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E},  // U
        {0x11, 0x11, 0x11, 0x11, 0x11, 0x0A, 0x04},  // V
        {0x11, 0x11, 0x11, 0x15, 0x15, 0x1B, 0x11},  // W
        {0x11, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x11},  // X
        {0x11, 0x11, 0x0A, 0x04, 0x04, 0x04, 0x04},  // Y
        {0x1F, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F},  // Z
    };

    if (ch >= 'a' && ch <= 'z') {
        ch = static_cast<char>(ch - 'a' + 'A');
    }
    if (ch >= '0' && ch <= '9') {
        return kDigits[ch - '0'];
    }
    if (ch >= 'A' && ch <= 'Z') {
        return kLetters[ch - 'A'];
    }
    switch (ch) {
        case '-': return kDash;
        case '+': return kPlus;
        case '.': return kDot;
        case ':': return kColon;
        case '|': return kPipe;
        case '/': return kSlash;
        case '%': return kPct;
        case '=': return kEq;
        case '(': return kLParen;
        case ')': return kRParen;
        case '_': return kUnder;
        default: return kSpace;
    }
}

void drawText5x7(SimImageBgr& img,
                 int x,
                 int y,
                 const std::string& text,
                 BgrColor color,
                 int scale = 2) noexcept {
    const int s = std::max(1, scale);
    int cursor_x = x;
    for (char ch : text) {
        const uint8_t* rows = glyph5x7(ch);
        for (int r = 0; r < 7; ++r) {
            const uint8_t bits = rows[r];
            for (int c = 0; c < 5; ++c) {
                if ((bits & (1U << (4 - c))) != 0U) {
                    fillRect(img, cursor_x + c * s, y + r * s, s, s, color);
                }
            }
        }
        cursor_x += 6 * s;
        if (cursor_x >= img.width - 6 * s) {
            break;
        }
    }
}

BgrColor colorForBottle(SimBottleColor color) noexcept {
    return (color == SimBottleColor::kBlue) ? kBottleBlueBgr : kBottleOrangeBgr;
}

// Exact OpenCV 8-bit BGR -> HSV conversion (H in [0..179], S in [0..255], V in [0..255]).
void bgrToOpenCvHsv(uint8_t b, uint8_t g, uint8_t r, int& out_h, int& out_s, int& out_v) noexcept {
    const int bi = static_cast<int>(b);
    const int gi = static_cast<int>(g);
    const int ri = static_cast<int>(r);
    const int vmax = std::max({bi, gi, ri});
    const int vmin = std::min({bi, gi, ri});
    const int diff = vmax - vmin;

    out_v = vmax;
    if (vmax == 0 || diff == 0) {
        out_s = 0;
        out_h = 0;
        return;
    }

    out_s = (diff * 255 + (vmax / 2)) / vmax;
    float hf = 0.0f;
    if (vmax == ri) {
        hf = 30.0f * static_cast<float>(gi - bi) / static_cast<float>(diff);
    } else if (vmax == gi) {
        hf = 60.0f + 30.0f * static_cast<float>(bi - ri) / static_cast<float>(diff);
    } else {
        hf = 120.0f + 30.0f * static_cast<float>(ri - gi) / static_cast<float>(diff);
    }
    if (hf < 0.0f) {
        hf += 180.0f;
    }
    int hi = static_cast<int>(std::lround(hf));
    if (hi >= 180) {
        hi -= 180;
    }
    out_h = std::clamp(hi, 0, 179);
}

void morph3x3Erode(const std::vector<uint8_t>& src,
                   std::vector<uint8_t>& dst,
                   int w,
                   int h) noexcept {
    dst.assign(static_cast<std::size_t>(w * h), 0U);
    for (int y = 1; y + 1 < h; ++y) {
        const std::size_t row = static_cast<std::size_t>(y * w);
        for (int x = 1; x + 1 < w; ++x) {
            const std::size_t idx = row + static_cast<std::size_t>(x);
            if (src[idx] == 0U) {
                continue;
            }
            if (src[idx - static_cast<std::size_t>(w) - 1U] != 0U &&
                src[idx - static_cast<std::size_t>(w)] != 0U &&
                src[idx - static_cast<std::size_t>(w) + 1U] != 0U &&
                src[idx - 1U] != 0U && src[idx + 1U] != 0U &&
                src[idx + static_cast<std::size_t>(w) - 1U] != 0U &&
                src[idx + static_cast<std::size_t>(w)] != 0U &&
                src[idx + static_cast<std::size_t>(w) + 1U] != 0U) {
                dst[idx] = 1U;
            }
        }
    }
}

void morph3x3Dilate(const std::vector<uint8_t>& src,
                    std::vector<uint8_t>& dst,
                    int w,
                    int h) noexcept {
    dst.assign(static_cast<std::size_t>(w * h), 0U);
    for (int y = 1; y + 1 < h; ++y) {
        const std::size_t row = static_cast<std::size_t>(y * w);
        for (int x = 1; x + 1 < w; ++x) {
            const std::size_t idx = row + static_cast<std::size_t>(x);
            if (src[idx] != 0U ||
                src[idx - static_cast<std::size_t>(w) - 1U] != 0U ||
                src[idx - static_cast<std::size_t>(w)] != 0U ||
                src[idx - static_cast<std::size_t>(w) + 1U] != 0U ||
                src[idx - 1U] != 0U || src[idx + 1U] != 0U ||
                src[idx + static_cast<std::size_t>(w) - 1U] != 0U ||
                src[idx + static_cast<std::size_t>(w)] != 0U ||
                src[idx + static_cast<std::size_t>(w) + 1U] != 0U) {
                dst[idx] = 1U;
            }
        }
    }
}

struct ConnectedBlob {
    int area = 0;
    int bx = 0;
    int by = 0;
    int bw = 0;
    int bh = 0;
    double cx = 0.0;
    double cy = 0.0;
};

std::vector<ConnectedBlob> extractConnectedBlobs8(const std::vector<uint8_t>& mask,
                                                  int w,
                                                  int h,
                                                  int min_area) {
    std::vector<ConnectedBlob> blobs;
    if (w <= 0 || h <= 0 || mask.size() < static_cast<std::size_t>(w * h)) {
        return blobs;
    }

    std::vector<uint8_t> visited(static_cast<std::size_t>(w * h), 0U);
    std::vector<int> queue;
    queue.reserve(2048);

    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            const int root = y * w + x;
            if (mask[static_cast<std::size_t>(root)] == 0U ||
                visited[static_cast<std::size_t>(root)] != 0U) {
                continue;
            }
            visited[static_cast<std::size_t>(root)] = 1U;
            queue.clear();
            queue.push_back(root);

            int min_x = x;
            int max_x = x;
            int min_y = y;
            int max_y = y;
            int64_t sum_x = 0;
            int64_t sum_y = 0;
            std::size_t head = 0;

            while (head < queue.size()) {
                const int cur = queue[head++];
                const int cy = cur / w;
                const int cx = cur - cy * w;
                min_x = std::min(min_x, cx);
                max_x = std::max(max_x, cx);
                min_y = std::min(min_y, cy);
                max_y = std::max(max_y, cy);
                sum_x += cx;
                sum_y += cy;

                for (int dy = -1; dy <= 1; ++dy) {
                    const int ny = cy + dy;
                    if (ny < 0 || ny >= h) {
                        continue;
                    }
                    for (int dx = -1; dx <= 1; ++dx) {
                        if (dx == 0 && dy == 0) {
                            continue;
                        }
                        const int nx = cx + dx;
                        if (nx < 0 || nx >= w) {
                            continue;
                        }
                        const int nb = ny * w + nx;
                        if (mask[static_cast<std::size_t>(nb)] != 0U &&
                            visited[static_cast<std::size_t>(nb)] == 0U) {
                            visited[static_cast<std::size_t>(nb)] = 1U;
                            queue.push_back(nb);
                        }
                    }
                }
            }

            const int area = static_cast<int>(queue.size());
            if (area >= min_area) {
                ConnectedBlob b{};
                b.area = area;
                b.bx = min_x;
                b.by = min_y;
                b.bw = max_x - min_x + 1;
                b.bh = max_y - min_y + 1;
                b.cx = static_cast<double>(sum_x) / static_cast<double>(area);
                b.cy = static_cast<double>(sum_y) / static_cast<double>(area);
                blobs.push_back(b);
            }
        }
    }

    return blobs;
}

bool containsLabel(const std::vector<std::string>& list, const std::string& target) {
    return std::find(list.begin(), list.end(), target) != list.end();
}

bool hasAnySpecificBottleLabel(const std::vector<std::string>& list) {
    for (const auto& s : list) {
        if (s.rfind("bottle_", 0) == 0) {
            return true;
        }
    }
    return false;
}

// ============================================================================
// Pure C++17 ITU-T T.81 Baseline Sequential DCT (4:4:4 JFIF) JPEG Encoder
// ============================================================================
namespace jpeg {

constexpr uint8_t kZigZag[64] = {
    0,  1,  8,  16, 9,  2,  3,  10, 17, 24, 32, 25, 18, 11, 4,  5,
    12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13, 6,  7,  14, 21, 28,
    35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51,
    58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63,
};

constexpr uint8_t kStdLumaQuantNatural[64] = {
    16, 11, 10, 16, 24,  40,  51,  61,  12, 12, 14, 19, 26,  58,  60,  55,
    14, 13, 16, 24, 40,  57,  69,  56,  14, 17, 22, 29, 51,  87,  80,  62,
    18, 22, 37, 56, 68,  109, 103, 77,  24, 35, 55, 64, 81,  104, 113, 92,
    49, 64, 78, 87, 103, 121, 120, 101, 72, 92, 95, 98, 112, 100, 103, 99,
};

constexpr uint8_t kStdChromaQuantNatural[64] = {
    17, 18, 24, 47, 99, 99, 99, 99, 18, 21, 26, 66, 99, 99, 99, 99,
    24, 26, 56, 99, 99, 99, 99, 99, 47, 66, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99,
};

constexpr uint8_t kBitsDcLuma[16] = {0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0};
constexpr uint8_t kValDcLuma[12] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11};

constexpr uint8_t kBitsDcChroma[16] = {0, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0};
constexpr uint8_t kValDcChroma[12] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11};

constexpr uint8_t kBitsAcLuma[16] = {0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 125};
constexpr uint8_t kValAcLuma[162] = {
    0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12, 0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61, 0x07,
    0x22, 0x71, 0x14, 0x32, 0x81, 0x91, 0xA1, 0x08, 0x23, 0x42, 0xB1, 0xC1, 0x15, 0x52, 0xD1, 0xF0,
    0x24, 0x33, 0x62, 0x72, 0x82, 0x09, 0x0A, 0x16, 0x17, 0x18, 0x19, 0x1A, 0x25, 0x26, 0x27, 0x28,
    0x29, 0x2A, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3A, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49,
    0x4A, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5A, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69,
    0x6A, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7A, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89,
    0x8A, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9A, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6, 0xA7,
    0xA8, 0xA9, 0xAA, 0xB2, 0xB3, 0xB4, 0xB5, 0xB6, 0xB7, 0xB8, 0xB9, 0xBA, 0xC2, 0xC3, 0xC4, 0xC5,
    0xC6, 0xC7, 0xC8, 0xC9, 0xCA, 0xD2, 0xD3, 0xD4, 0xD5, 0xD6, 0xD7, 0xD8, 0xD9, 0xDA, 0xE1, 0xE2,
    0xE3, 0xE4, 0xE5, 0xE6, 0xE7, 0xE8, 0xE9, 0xEA, 0xF1, 0xF2, 0xF3, 0xF4, 0xF5, 0xF6, 0xF7, 0xF8,
    0xF9, 0xFA,
};

constexpr uint8_t kBitsAcChroma[16] = {0, 2, 1, 2, 4, 4, 3, 4, 7, 5, 4, 4, 0, 1, 2, 119};
constexpr uint8_t kValAcChroma[162] = {
    0x00, 0x01, 0x02, 0x03, 0x11, 0x04, 0x05, 0x21, 0x31, 0x06, 0x12, 0x41, 0x51, 0x07, 0x61, 0x71,
    0x13, 0x22, 0x32, 0x81, 0x08, 0x14, 0x42, 0x91, 0xA1, 0xB1, 0xC1, 0x09, 0x23, 0x33, 0x52, 0xF0,
    0x15, 0x62, 0x72, 0xD1, 0x0A, 0x16, 0x24, 0x34, 0xE1, 0x25, 0xF1, 0x17, 0x18, 0x19, 0x1A, 0x26,
    0x27, 0x28, 0x29, 0x2A, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3A, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48,
    0x49, 0x4A, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5A, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68,
    0x69, 0x6A, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7A, 0x82, 0x83, 0x84, 0x85, 0x86, 0x87,
    0x88, 0x89, 0x8A, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9A, 0xA2, 0xA3, 0xA4, 0xA5,
    0xA6, 0xA7, 0xA8, 0xA9, 0xAA, 0xB2, 0xB3, 0xB4, 0xB5, 0xB6, 0xB7, 0xB8, 0xB9, 0xBA, 0xC2, 0xC3,
    0xC4, 0xC5, 0xC6, 0xC7, 0xC8, 0xC9, 0xCA, 0xD2, 0xD3, 0xD4, 0xD5, 0xD6, 0xD7, 0xD8, 0xD9, 0xDA,
    0xE2, 0xE3, 0xE4, 0xE5, 0xE6, 0xE7, 0xE8, 0xE9, 0xEA, 0xF2, 0xF3, 0xF4, 0xF5, 0xF6, 0xF7, 0xF8,
    0xF9, 0xFA,
};

struct HuffCode {
    uint16_t code = 0;
    uint8_t len = 0;
};

void buildHuffTable(const uint8_t bits[16],
                    const uint8_t* vals,
                    std::size_t num_vals,
                    std::array<HuffCode, 256>& table) noexcept {
    table.fill(HuffCode{0, 0});
    uint16_t code = 0;
    std::size_t k = 0;
    for (int len = 1; len <= 16; ++len) {
        const uint8_t count = bits[len - 1];
        for (uint8_t i = 0; i < count && k < num_vals; ++i) {
            table[vals[k++]] = HuffCode{code++, static_cast<uint8_t>(len)};
        }
        code = static_cast<uint16_t>(code << 1U);
    }
}

struct BitWriter {
    std::vector<uint8_t>& out;
    uint32_t bit_buf = 0;
    int bit_count = 0;

    void putBits(uint16_t bits, uint8_t len) {
        if (len == 0) {
            return;
        }
        bit_buf = (bit_buf << len) | (static_cast<uint32_t>(bits) & ((1U << len) - 1U));
        bit_count += static_cast<int>(len);
        while (bit_count >= 8) {
            bit_count -= 8;
            const uint8_t byte = static_cast<uint8_t>((bit_buf >> bit_count) & 0xFFU);
            out.push_back(byte);
            if (byte == 0xFFU) {
                out.push_back(0x00U);
            }
        }
    }

    void flushPadOnes() {
        if (bit_count > 0) {
            const uint8_t pad_len = static_cast<uint8_t>(8 - bit_count);
            putBits(static_cast<uint16_t>((1U << pad_len) - 1U), pad_len);
        }
    }
};

uint8_t magnitudeCategory(int v, uint16_t& out_bits) noexcept {
    if (v == 0) {
        out_bits = 0;
        return 0;
    }
    const int av = (v < 0) ? -v : v;
    uint8_t cat = 0;
    int tmp = av;
    while (tmp > 0) {
        tmp >>= 1;
        ++cat;
    }
    if (v > 0) {
        out_bits = static_cast<uint16_t>(v);
    } else {
        out_bits = static_cast<uint16_t>((1 << cat) - 1 + v);
    }
    return cat;
}

const std::array<std::array<float, 8>, 8>& dctCosTable() noexcept {
    static const std::array<std::array<float, 8>, 8> kTable = []() {
        std::array<std::array<float, 8>, 8> t{};
        for (int u = 0; u < 8; ++u) {
            const float cu = (u == 0) ? (0.5f / std::sqrt(2.0f)) : 0.5f;
            for (int x = 0; x < 8; ++x) {
                t[static_cast<std::size_t>(u)][static_cast<std::size_t>(x)] =
                    cu * std::cos((2.0f * static_cast<float>(x) + 1.0f) * static_cast<float>(u) *
                                  kPi / 16.0f);
            }
        }
        return t;
    }();
    return kTable;
}

void fdct8x8(const float in_blk[64], float out_blk[64]) noexcept {
    const auto& c = dctCosTable();
    float tmp[64];
    for (int y = 0; y < 8; ++y) {
        for (int u = 0; u < 8; ++u) {
            float sum = 0.0f;
            for (int x = 0; x < 8; ++x) {
                sum += c[static_cast<std::size_t>(u)][static_cast<std::size_t>(x)] *
                       in_blk[y * 8 + x];
            }
            tmp[y * 8 + u] = sum;
        }
    }
    for (int v = 0; v < 8; ++v) {
        for (int u = 0; u < 8; ++u) {
            float sum = 0.0f;
            for (int y = 0; y < 8; ++y) {
                sum += c[static_cast<std::size_t>(v)][static_cast<std::size_t>(y)] *
                       tmp[y * 8 + u];
            }
            out_blk[v * 8 + u] = sum;
        }
    }
}

void encodeBlock(const float samples[64],
                 const uint8_t qtable_zz[64],
                 int& prev_dc,
                 const std::array<HuffCode, 256>& dc_table,
                 const std::array<HuffCode, 256>& ac_table,
                 BitWriter& bw) {
    float dct[64];
    fdct8x8(samples, dct);

    int zz[64];
    for (int i = 0; i < 64; ++i) {
        const float q = static_cast<float>(qtable_zz[i]);
        zz[i] = static_cast<int>(std::lround(dct[kZigZag[i]] / q));
    }

    const int diff = zz[0] - prev_dc;
    prev_dc = zz[0];
    uint16_t mag_bits = 0;
    const uint8_t dc_cat = magnitudeCategory(diff, mag_bits);
    const HuffCode dc_hc = dc_table[dc_cat];
    bw.putBits(dc_hc.code, dc_hc.len);
    bw.putBits(mag_bits, dc_cat);

    int last_nz = 63;
    while (last_nz > 0 && zz[last_nz] == 0) {
        --last_nz;
    }

    int zero_run = 0;
    for (int i = 1; i <= last_nz; ++i) {
        if (zz[i] == 0) {
            ++zero_run;
            continue;
        }
        while (zero_run >= 16) {
            const HuffCode zrl = ac_table[0xF0U];
            bw.putBits(zrl.code, zrl.len);
            zero_run -= 16;
        }
        uint16_t ac_bits = 0;
        const uint8_t ac_cat = magnitudeCategory(zz[i], ac_bits);
        const uint8_t sym = static_cast<uint8_t>((zero_run << 4) | ac_cat);
        const HuffCode ac_hc = ac_table[sym];
        bw.putBits(ac_hc.code, ac_hc.len);
        bw.putBits(ac_bits, ac_cat);
        zero_run = 0;
    }

    if (last_nz < 63) {
        const HuffCode eob = ac_table[0x00U];
        bw.putBits(eob.code, eob.len);
    }
}

void appendBe16(std::vector<uint8_t>& buf, uint16_t v) {
    buf.push_back(static_cast<uint8_t>((v >> 8U) & 0xFFU));
    buf.push_back(static_cast<uint8_t>(v & 0xFFU));
}

void appendDhtSegment(std::vector<uint8_t>& buf,
                      uint8_t tc_th,
                      const uint8_t bits[16],
                      const uint8_t* vals,
                      std::size_t num_vals) {
    buf.push_back(0xFFU);
    buf.push_back(0xC4U);
    appendBe16(buf, static_cast<uint16_t>(2U + 1U + 16U + num_vals));
    buf.push_back(tc_th);
    buf.insert(buf.end(), bits, bits + 16);
    buf.insert(buf.end(), vals, vals + num_vals);
}

}  // namespace jpeg

}  // namespace

std::vector<uint8_t> SimImageBgr::toGrayscaleLuma() const {
    if (empty()) {
        return {};
    }
    const std::size_t n = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
    std::vector<uint8_t> gray(n, 0U);
    for (std::size_t i = 0; i < n; ++i) {
        const uint32_t b = data[i * 3U + 0U];
        const uint32_t g = data[i * 3U + 1U];
        const uint32_t r = data[i * 3U + 2U];
        gray[i] = static_cast<uint8_t>((29U * b + 150U * g + 77U * r + 128U) >> 8U);
    }
    return gray;
}

std::vector<uint8_t> encodeBaselineJpeg(const SimImageBgr& img, int quality) {
    std::vector<uint8_t> out;
    if (img.empty() || img.width > 65535 || img.height > 65535) {
        return out;
    }

    const int q = std::clamp(quality, 1, 100);
    const int scale = (q < 50) ? (5000 / q) : (200 - q * 2);

    uint8_t q_luma_zz[64];
    uint8_t q_chroma_zz[64];
    for (int i = 0; i < 64; ++i) {
        const int nat = jpeg::kZigZag[i];
        const int ql = (static_cast<int>(jpeg::kStdLumaQuantNatural[nat]) * scale + 50) / 100;
        const int qc = (static_cast<int>(jpeg::kStdChromaQuantNatural[nat]) * scale + 50) / 100;
        q_luma_zz[i] = static_cast<uint8_t>(std::clamp(ql, 1, 255));
        q_chroma_zz[i] = static_cast<uint8_t>(std::clamp(qc, 1, 255));
    }

    std::array<jpeg::HuffCode, 256> dc_luma{};
    std::array<jpeg::HuffCode, 256> dc_chroma{};
    std::array<jpeg::HuffCode, 256> ac_luma{};
    std::array<jpeg::HuffCode, 256> ac_chroma{};
    jpeg::buildHuffTable(jpeg::kBitsDcLuma, jpeg::kValDcLuma, 12U, dc_luma);
    jpeg::buildHuffTable(jpeg::kBitsDcChroma, jpeg::kValDcChroma, 12U, dc_chroma);
    jpeg::buildHuffTable(jpeg::kBitsAcLuma, jpeg::kValAcLuma, 162U, ac_luma);
    jpeg::buildHuffTable(jpeg::kBitsAcChroma, jpeg::kValAcChroma, 162U, ac_chroma);

    out.reserve(static_cast<std::size_t>(img.width * img.height) / 4U + 1024U);

    // SOI + JFIF APP0
    const uint8_t app0[] = {
        0xFFU, 0xD8U, 0xFFU, 0xE0U, 0x00U, 0x10U, 'J',  'F',  'I',  'F',
        0x00U, 0x01U, 0x01U, 0x01U, 0x00U, 0x48U, 0x00U, 0x48U, 0x00U, 0x00U,
    };
    out.insert(out.end(), std::begin(app0), std::end(app0));

    // DQT (table 0 = luma, table 1 = chroma)
    out.push_back(0xFFU);
    out.push_back(0xDBU);
    jpeg::appendBe16(out, 2U + 65U + 65U);
    out.push_back(0x00U);
    out.insert(out.end(), std::begin(q_luma_zz), std::end(q_luma_zz));
    out.push_back(0x01U);
    out.insert(out.end(), std::begin(q_chroma_zz), std::end(q_chroma_zz));

    // SOF0 (Baseline DCT, 3 components 4:4:4 1x1 sampling for crisp color boundaries)
    out.push_back(0xFFU);
    out.push_back(0xC0U);
    jpeg::appendBe16(out, 17U);
    out.push_back(8U);
    jpeg::appendBe16(out, static_cast<uint16_t>(img.height));
    jpeg::appendBe16(out, static_cast<uint16_t>(img.width));
    out.push_back(3U);
    out.push_back(1U);
    out.push_back(0x11U);
    out.push_back(0U);
    out.push_back(2U);
    out.push_back(0x11U);
    out.push_back(1U);
    out.push_back(3U);
    out.push_back(0x11U);
    out.push_back(1U);

    // DHT (4 standard baseline tables)
    jpeg::appendDhtSegment(out, 0x00U, jpeg::kBitsDcLuma, jpeg::kValDcLuma, 12U);
    jpeg::appendDhtSegment(out, 0x10U, jpeg::kBitsAcLuma, jpeg::kValAcLuma, 162U);
    jpeg::appendDhtSegment(out, 0x01U, jpeg::kBitsDcChroma, jpeg::kValDcChroma, 12U);
    jpeg::appendDhtSegment(out, 0x11U, jpeg::kBitsAcChroma, jpeg::kValAcChroma, 162U);

    // SOS
    const uint8_t sos[] = {
        0xFFU, 0xDAU, 0x00U, 0x0CU, 0x03U, 0x01U, 0x00U,
        0x02U, 0x11U, 0x03U, 0x11U, 0x00U, 0x3FU, 0x00U,
    };
    out.insert(out.end(), std::begin(sos), std::end(sos));

    jpeg::BitWriter bw{out, 0U, 0};
    int prev_dc_y = 0;
    int prev_dc_cb = 0;
    int prev_dc_cr = 0;

    float blk_y[64];
    float blk_cb[64];
    float blk_cr[64];

    for (int by = 0; by < img.height; by += 8) {
        for (int bx = 0; bx < img.width; bx += 8) {
            for (int dy = 0; dy < 8; ++dy) {
                const int py = std::min(img.height - 1, by + dy);
                const uint8_t* row = img.rowPtr(py);
                for (int dx = 0; dx < 8; ++dx) {
                    const int px = std::min(img.width - 1, bx + dx);
                    const uint8_t* p = row + static_cast<std::size_t>(px) * 3U;
                    const float b = static_cast<float>(p[0]);
                    const float g = static_cast<float>(p[1]);
                    const float r = static_cast<float>(p[2]);
                    const int idx = dy * 8 + dx;
                    blk_y[idx] = 0.29900f * r + 0.58700f * g + 0.11400f * b - 128.0f;
                    blk_cb[idx] = -0.168736f * r - 0.331264f * g + 0.50000f * b;
                    blk_cr[idx] = 0.50000f * r - 0.418688f * g - 0.081312f * b;
                }
            }
            jpeg::encodeBlock(blk_y, q_luma_zz, prev_dc_y, dc_luma, ac_luma, bw);
            jpeg::encodeBlock(blk_cb, q_chroma_zz, prev_dc_cb, dc_chroma, ac_chroma, bw);
            jpeg::encodeBlock(blk_cr, q_chroma_zz, prev_dc_cr, dc_chroma, ac_chroma, bw);
        }
    }

    bw.flushPadOnes();
    out.push_back(0xFFU);
    out.push_back(0xD9U);
    return out;
}

// ============================================================================
// SimHsvDetector
// ============================================================================
SimHsvDetector::SimHsvDetector(SimHsvDetectorConfig cfg) : cfg_(std::move(cfg)) {}

std::vector<perception::Detection> SimHsvDetector::detectGlobal(
    const SimImageBgr& bgr,
    const algo::HomographyMapper& homography,
    bool use_bottom_anchor,
    const std::vector<std::string>& allowed_labels) const {
    std::vector<perception::Detection> out;
    if (bgr.empty() || !homography.isValid()) {
        return out;
    }

    const int w = bgr.width;
    const int h = bgr.height;
    const std::size_t n = static_cast<std::size_t>(w * h);
    const bool legacy_generic_only =
        !allowed_labels.empty() && containsLabel(allowed_labels, "bottle") &&
        !hasAnySpecificBottleLabel(allowed_labels);

    const int top_cut = std::clamp(
        static_cast<int>(static_cast<float>(h) * cfg_.global_roi_ymin_norm), 0, h);
    const float inv_w = 1.0f / static_cast<float>(w);
    const float inv_h = 1.0f / static_cast<float>(h);

    std::vector<uint8_t> raw_mask(n, 0U);
    std::vector<uint8_t> tmp_a;
    std::vector<uint8_t> tmp_b;

    for (const auto& prof : cfg_.global_profiles) {
        const bool explicitly_allowed =
            allowed_labels.empty() || containsLabel(allowed_labels, "any") ||
            containsLabel(allowed_labels, prof.label) || legacy_generic_only;
        if (!explicitly_allowed) {
            continue;
        }

        std::fill(raw_mask.begin(), raw_mask.end(), 0U);
        for (int y = top_cut; y < h; ++y) {
            const uint8_t* row = bgr.rowPtr(y);
            const std::size_t row_off = static_cast<std::size_t>(y * w);
            for (int x = 0; x < w; ++x) {
                const uint8_t* p = row + static_cast<std::size_t>(x) * 3U;
                int hv = 0;
                int sv = 0;
                int vv = 0;
                bgrToOpenCvHsv(p[0], p[1], p[2], hv, sv, vv);
                if (hv >= prof.h_min && hv <= prof.h_max && sv >= prof.s_min &&
                    sv <= prof.s_max && vv >= prof.v_min && vv <= prof.v_max) {
                    raw_mask[row_off + static_cast<std::size_t>(x)] = 1U;
                }
            }
        }

        // 3x3 open followed by 3x3 close
        morph3x3Erode(raw_mask, tmp_a, w, h);
        morph3x3Dilate(tmp_a, tmp_b, w, h);
        morph3x3Dilate(tmp_b, tmp_a, w, h);
        morph3x3Erode(tmp_a, tmp_b, w, h);

        const auto blobs = extractConnectedBlobs8(tmp_b, w, h, cfg_.global_min_area);
        const ConnectedBlob* best = nullptr;
        double best_score = 0.0;

        for (const auto& b : blobs) {
            if (b.bw < 18 || b.bh < 18 || b.bw > 260 || b.bh > 260) {
                continue;
            }
            const float aspect = static_cast<float>(b.bw) / static_cast<float>(b.bh);
            if (aspect < 0.30f || aspect > 3.0f) {
                continue;
            }
            const float u = (static_cast<float>(b.bx) + 0.5f * static_cast<float>(b.bw)) * inv_w;
            const float ay = use_bottom_anchor
                                 ? (static_cast<float>(b.by) + 0.92f * static_cast<float>(b.bh))
                                 : (static_cast<float>(b.by) + 0.5f * static_cast<float>(b.bh));
            const float v = ay * inv_h;
            const auto xy = homography.mapNormalizedToDesk(u, v);
            if (!xy.has_value()) {
                continue;
            }
            if (xy->x < cfg_.workspace_x_min_mm || xy->x > cfg_.workspace_x_max_mm ||
                xy->y < cfg_.workspace_y_min_mm || xy->y > cfg_.workspace_y_max_mm) {
                continue;
            }
            const double score = static_cast<double>(b.area);
            if (score > best_score) {
                best_score = score;
                best = &b;
            }
        }

        if (best != nullptr) {
            perception::Detection det{};
            det.class_id = 39;
            det.label = legacy_generic_only ? std::string("bottle") : prof.label;
            det.confidence = 0.85f;
            det.x1 = static_cast<float>(best->bx);
            det.y1 = static_cast<float>(best->by);
            det.x2 = static_cast<float>(best->bx + best->bw);
            det.y2 = static_cast<float>(best->by + best->bh);
            out.push_back(std::move(det));
        }
    }

    return out;
}

std::optional<perception::Detection> SimHsvDetector::detectWrist(
    const SimImageBgr& bgr,
    float gripper_mask_ratio,
    const std::string& expected_label) const {
    if (bgr.empty()) {
        return std::nullopt;
    }

    const int w = bgr.width;
    const int h = bgr.height;
    const std::size_t n = static_cast<std::size_t>(w * h);
    const int y_cut = std::clamp(
        static_cast<int>(static_cast<float>(h) * gripper_mask_ratio), 0, h);
    const double ref_cx = 0.5 * static_cast<double>(w);
    const double ref_cy = 0.42 * static_cast<double>(h);
    const bool filter_specific =
        !expected_label.empty() && expected_label != "any" && expected_label != "bottle";

    std::vector<uint8_t> raw_mask(n, 0U);
    std::vector<uint8_t> tmp_a;
    std::vector<uint8_t> tmp_b;

    std::optional<perception::Detection> best_det;
    double best_score = 0.0;

    for (const auto& prof : cfg_.wrist_profiles) {
        if (filter_specific && prof.label != expected_label) {
            continue;
        }

        std::fill(raw_mask.begin(), raw_mask.end(), 0U);
        for (int y = 0; y < y_cut; ++y) {
            const uint8_t* row = bgr.rowPtr(y);
            const std::size_t row_off = static_cast<std::size_t>(y * w);
            for (int x = 0; x < w; ++x) {
                const uint8_t* p = row + static_cast<std::size_t>(x) * 3U;
                int hv = 0;
                int sv = 0;
                int vv = 0;
                bgrToOpenCvHsv(p[0], p[1], p[2], hv, sv, vv);
                if (hv >= prof.h_min && hv <= prof.h_max && sv >= prof.s_min &&
                    sv <= prof.s_max && vv >= prof.v_min && vv <= prof.v_max) {
                    raw_mask[row_off + static_cast<std::size_t>(x)] = 1U;
                }
            }
        }

        morph3x3Erode(raw_mask, tmp_a, w, h);
        morph3x3Dilate(tmp_a, tmp_b, w, h);
        morph3x3Dilate(tmp_b, tmp_a, w, h);
        morph3x3Erode(tmp_a, tmp_b, w, h);

        const auto blobs = extractConnectedBlobs8(tmp_b, w, h, cfg_.wrist_min_area);
        for (const auto& b : blobs) {
            if (b.bw < 18 || b.bh < 18) {
                continue;
            }
            if (prof.reject_left_wood_strip) {
                const int img_area = w * h;
                if ((b.bx <= 18 && b.bh > static_cast<int>(0.35 * static_cast<double>(h))) ||
                    b.area > static_cast<int>(0.40 * static_cast<double>(img_area))) {
                    continue;
                }
            }
            const float aspect = static_cast<float>(b.bw) / static_cast<float>(b.bh);
            if (aspect < 0.35f || aspect > 2.8f) {
                continue;
            }
            const double dist_norm = std::hypot((b.cx - ref_cx) / static_cast<double>(w),
                                                (b.cy - ref_cy) / static_cast<double>(h));
            const double score = static_cast<double>(b.area) / (1.0 + 3.5 * dist_norm);
            if (score > best_score) {
                best_score = score;
                perception::Detection det{};
                det.class_id = 39;
                det.label = prof.label;
                det.confidence = 0.85f;
                det.x1 = static_cast<float>(b.bx);
                det.y1 = static_cast<float>(b.by);
                det.x2 = static_cast<float>(b.bx + b.bw);
                det.y2 = static_cast<float>(b.by + b.bh);
                best_det = std::move(det);
            }
        }
    }

    return best_det;
}

// ============================================================================
// SimDeskWorld
// ============================================================================
algo::HomographyMapper SimDeskWorld::makeDefaultHomography() {
    // Realistic oblique-overhead desk homography mapping desk [135..385] x [-140..+140] mm
    // cleanly into u in [0.14..0.86], v in [0.35..0.87] (strictly below global_roi_ymin_norm=0.255).
    const std::vector<algo::CalibrationPair> pairs = {
        {0.18f, 0.36f, 140.0f, 140.0f},
        {0.82f, 0.36f, 140.0f, -140.0f},
        {0.86f, 0.86f, 380.0f, -140.0f},
        {0.14f, 0.86f, 380.0f, 140.0f},
    };
    algo::HomographyMapper mapper;
    (void)mapper.fit(pairs);
    return mapper;
}

std::vector<SimDeskObject> SimDeskWorld::makeDefaultBottles() {
    SimDeskObject orange{};
    orange.id = "orange_0";
    orange.label = "bottle_orange";
    orange.color = SimBottleColor::kOrange;
    orange.x_mm = 245.0f;
    orange.y_mm = 15.0f;
    orange.z_mm = 0.0f;

    SimDeskObject blue{};
    blue.id = "blue_0";
    blue.label = "bottle_blue";
    blue.color = SimBottleColor::kBlue;
    blue.x_mm = 310.0f;
    blue.y_mm = -65.0f;
    blue.z_mm = 0.0f;

    return {orange, blue};
}

std::vector<SimDropSlot> SimDeskWorld::makeDefaultDropSlots() {
    return {
        {"default_orange", "bottle_orange", 362.0f, -18.0f, 35.0f},
        {"default_blue", "bottle_blue", 286.0f, -78.0f, 35.0f},
    };
}

SimDeskWorld::SimDeskWorld(SimDeskWorldConfig cfg, algo::HomographyMapper homography)
    : cfg_(std::move(cfg)),
      homography_(std::move(homography)),
      objects_(makeDefaultBottles()),
      drop_slots_(makeDefaultDropSlots()),
      commanded_pose_(cfg_.initial_pose) {
    if (!homography_.isValid()) {
        homography_ = makeDefaultHomography();
    }
    arm_state_.timestamp_ms = core::steadyNowMs();
    arm_state_.gripper_pose = cfg_.initial_pose;
    arm_state_.lamp_pose = cfg_.initial_pose;
    arm_state_.supply_mv = cfg_.supply_mv;
    arm_state_.link_ok = 1U;
    arm_state_.light_percent = 0U;
    for (int i = 0; i < 6; ++i) {
        arm_state_.servo_temp_c[i] = 28;
    }
    updateGraspAndPoseLocked(cfg_.initial_pose, arm_state_.timestamp_ms);
}

algo::HomographyMapper SimDeskWorld::homography() const {
    std::lock_guard<std::mutex> lock(mu_);
    return homography_;
}

void SimDeskWorld::setHomography(algo::HomographyMapper homography) {
    std::lock_guard<std::mutex> lock(mu_);
    homography_ = std::move(homography);
}

void SimDeskWorld::setObjects(std::vector<SimDeskObject> objects) {
    std::lock_guard<std::mutex> lock(mu_);
    objects_ = std::move(objects);
    held_object_id_.clear();
    for (const auto& obj : objects_) {
        if (obj.held_by_gripper) {
            held_object_id_ = obj.id;
            break;
        }
    }
}

std::vector<SimDeskObject> SimDeskWorld::objects() const {
    std::lock_guard<std::mutex> lock(mu_);
    return objects_;
}

bool SimDeskWorld::upsertObject(const SimDeskObject& obj) {
    if (obj.id.empty()) {
        return false;
    }
    std::lock_guard<std::mutex> lock(mu_);
    for (auto& existing : objects_) {
        if (existing.id == obj.id) {
            const bool was_held = existing.held_by_gripper;
            existing = obj;
            if (was_held && !obj.held_by_gripper && held_object_id_ == obj.id) {
                held_object_id_.clear();
            } else if (obj.held_by_gripper) {
                held_object_id_ = obj.id;
            }
            return true;
        }
    }
    objects_.push_back(obj);
    if (obj.held_by_gripper) {
        held_object_id_ = obj.id;
    }
    return true;
}

bool SimDeskWorld::removeObject(const std::string& id) {
    std::lock_guard<std::mutex> lock(mu_);
    const auto it = std::remove_if(objects_.begin(), objects_.end(),
                                   [&id](const SimDeskObject& o) { return o.id == id; });
    if (it == objects_.end()) {
        return false;
    }
    objects_.erase(it, objects_.end());
    if (held_object_id_ == id) {
        held_object_id_.clear();
    }
    return true;
}

void SimDeskWorld::setDropSlots(std::vector<SimDropSlot> slots) {
    std::lock_guard<std::mutex> lock(mu_);
    drop_slots_ = std::move(slots);
}

std::vector<SimDropSlot> SimDeskWorld::dropSlots() const {
    std::lock_guard<std::mutex> lock(mu_);
    return drop_slots_;
}

void SimDeskWorld::updateGraspAndPoseLocked(const core::ArmPose& target_pose,
                                            core::SteadyMs ts_ms) {
    commanded_pose_ = target_pose;
    core::ArmPose actual = target_pose;

    // 1. Check claw release
    if (!held_object_id_.empty() && target_pose.claw_deg <= cfg_.claw_release_threshold_deg) {
        for (auto& obj : objects_) {
            if (obj.id == held_object_id_) {
                obj.held_by_gripper = false;
                obj.x_mm = target_pose.x_mm;
                obj.y_mm = target_pose.y_mm;
                obj.z_mm = 0.0f;
                break;
            }
        }
        held_object_id_.clear();
    }

    // 2. Check claw grasp capture when closing
    if (target_pose.claw_deg >= cfg_.claw_close_threshold_deg) {
        if (held_object_id_.empty() && !simulate_empty_grasp_ &&
            target_pose.z_mm >= cfg_.grasp_min_z_mm && target_pose.z_mm <= cfg_.grasp_max_z_mm) {
            SimDeskObject* best_obj = nullptr;
            float best_dist = cfg_.grasp_capture_radius_mm;
            for (auto& obj : objects_) {
                if (obj.held_by_gripper || obj.toppled) {
                    continue;
                }
                const float dist =
                    std::hypot(obj.x_mm - target_pose.x_mm, obj.y_mm - target_pose.y_mm);
                if (dist <= best_dist) {
                    best_dist = dist;
                    best_obj = &obj;
                }
            }
            if (best_obj != nullptr) {
                best_obj->held_by_gripper = true;
                held_object_id_ = best_obj->id;
            }
        }

        // Closed-loop 0x0B proprioceptive feedback:
        // Physical bottle body blocks jaw closure at ~-10 deg; empty/slipped jaw closes to +12 deg.
        if (!held_object_id_.empty()) {
            actual.claw_deg = cfg_.grasped_claw_feedback_deg;
        } else {
            actual.claw_deg = std::max(target_pose.claw_deg, cfg_.empty_closed_claw_feedback_deg);
        }
    }

    // 3. Synchronously carry held bottle with 6-DOF gripper TCP
    if (!held_object_id_.empty()) {
        for (auto& obj : objects_) {
            if (obj.id == held_object_id_) {
                obj.x_mm = actual.x_mm;
                obj.y_mm = actual.y_mm;
                obj.z_mm = std::max(0.0f, actual.z_mm - 105.0f);
                break;
            }
        }
    }

    arm_state_.timestamp_ms = (ts_ms > 0) ? ts_ms : core::steadyNowMs();
    arm_state_.gripper_pose = actual;
    arm_state_.lamp_pose = actual;
    arm_state_.lamp_pose.z_mm += 25.0f;

    const float base_yaw_deg = safety::SafetyGuard::computeBaseYawDeg(actual.x_mm, actual.y_mm);
    arm_state_.servo_pulses[0] = algo::DoaYawMapper::yawDegToPulse(base_yaw_deg);
    arm_state_.servo_pulses[1] = static_cast<int16_t>(
        std::clamp(2048 + static_cast<int>(std::lround((actual.x_mm - 200.0f) * 2.5f)), 500, 3600));
    arm_state_.servo_pulses[2] = static_cast<int16_t>(
        std::clamp(2048 + static_cast<int>(std::lround((actual.z_mm - 200.0f) * 2.5f)), 500, 3600));
    arm_state_.servo_pulses[3] = static_cast<int16_t>(
        std::clamp(2048 + static_cast<int>(std::lround(actual.pitch_deg * 11.37f)), 500, 3600));
    arm_state_.servo_pulses[4] = static_cast<int16_t>(
        std::clamp(2048 + static_cast<int>(std::lround(actual.roll_deg * 11.37f)), 500, 3600));
    arm_state_.servo_pulses[5] = static_cast<int16_t>(
        std::clamp(2048 + static_cast<int>(std::lround(actual.claw_deg * 11.37f)), 500, 3600));
}

core::Status SimDeskWorld::commandPose(const core::ArmPose& target_pose, core::SteadyMs now_ms) {
    if (!std::isfinite(target_pose.x_mm) || !std::isfinite(target_pose.y_mm) ||
        !std::isfinite(target_pose.z_mm) || !std::isfinite(target_pose.pitch_deg) ||
        !std::isfinite(target_pose.roll_deg) || !std::isfinite(target_pose.claw_deg)) {
        return core::Status::Error(core::ErrorCode::kInvalidArg, "Non-finite simulated ArmPose");
    }
    std::lock_guard<std::mutex> lock(mu_);
    updateGraspAndPoseLocked(target_pose, now_ms);
    return core::Status::Ok();
}

core::Status SimDeskWorld::stepSkillCommand(const core::SkillCmdMsg& cmd, core::SteadyMs now_ms) {
    std::lock_guard<std::mutex> lock(mu_);
    const core::SteadyMs ts = (now_ms > 0) ? now_ms : core::steadyNowMs();

    switch (cmd.action) {
        case core::SkillAction::kMovePose:
            updateGraspAndPoseLocked(cmd.target_pose, ts);
            return core::Status::Ok();
        case core::SkillAction::kHome: {
            core::ArmPose park = cfg_.initial_pose;
            if (!held_object_id_.empty()) {
                // Preserve closed claw if holding an object!
                park.claw_deg = arm_state_.gripper_pose.claw_deg;
            }
            updateGraspAndPoseLocked(park, ts);
            return core::Status::Ok();
        }
        case core::SkillAction::kLookAtYaw: {
            const float r = std::max(
                80.0f, safety::SafetyGuard::computeHorizontalRadiusMm(
                           arm_state_.gripper_pose.x_mm, arm_state_.gripper_pose.y_mm));
            const float yaw_rad = cmd.target_yaw_deg * kDegToRad;
            core::ArmPose next = arm_state_.gripper_pose;
            next.x_mm = r * std::cos(yaw_rad);
            next.y_mm = -r * std::sin(yaw_rad);
            updateGraspAndPoseLocked(next, ts);
            return core::Status::Ok();
        }
        case core::SkillAction::kSetLightPwm:
            arm_state_.light_percent = std::min<uint8_t>(cmd.light_percent, 100U);
            spotlight_.light_percent = arm_state_.light_percent;
            spotlight_.active = (arm_state_.light_percent > 0U);
            spotlight_.target_x_mm = arm_state_.gripper_pose.x_mm;
            spotlight_.target_y_mm = arm_state_.gripper_pose.y_mm;
            arm_state_.timestamp_ms = ts;
            return core::Status::Ok();
        case core::SkillAction::kSetPrivacyCover:
            arm_state_.privacy_closed = (cmd.privacy_close != 0U) ? 1U : 0U;
            arm_state_.timestamp_ms = ts;
            return core::Status::Ok();
        case core::SkillAction::kStop:
        case core::SkillAction::kEmergencyTorqueOff:
            arm_state_.is_moving = 0U;
            arm_state_.timestamp_ms = ts;
            return core::Status::Ok();
        default:
            arm_state_.timestamp_ms = ts;
            return core::Status::Ok();
    }
}

void SimDeskWorld::setLightPercent(uint8_t percent) noexcept {
    std::lock_guard<std::mutex> lock(mu_);
    const uint8_t clamped = std::min<uint8_t>(percent, 100U);
    arm_state_.light_percent = clamped;
    spotlight_.light_percent = clamped;
    spotlight_.active = (clamped > 0U);
    if (spotlight_.active) {
        spotlight_.target_x_mm = arm_state_.gripper_pose.x_mm;
        spotlight_.target_y_mm = arm_state_.gripper_pose.y_mm;
    }
}

uint8_t SimDeskWorld::lightPercent() const noexcept {
    std::lock_guard<std::mutex> lock(mu_);
    return arm_state_.light_percent;
}

void SimDeskWorld::setSpotlight(float x_mm,
                                float y_mm,
                                uint8_t light_pct,
                                float cone_radius_mm) noexcept {
    std::lock_guard<std::mutex> lock(mu_);
    const uint8_t clamped = std::min<uint8_t>(light_pct, 100U);
    arm_state_.light_percent = clamped;
    spotlight_.active = (clamped > 0U);
    spotlight_.target_x_mm = x_mm;
    spotlight_.target_y_mm = y_mm;
    spotlight_.light_percent = clamped;
    spotlight_.cone_radius_mm = std::max(15.0f, cone_radius_mm);
}

void SimDeskWorld::clearSpotlight() noexcept {
    std::lock_guard<std::mutex> lock(mu_);
    arm_state_.light_percent = 0U;
    spotlight_.active = false;
    spotlight_.light_percent = 0U;
}

SimSpotlightState SimDeskWorld::spotlight() const noexcept {
    std::lock_guard<std::mutex> lock(mu_);
    return spotlight_;
}

void SimDeskWorld::setSimulateEmptyGrasp(bool enabled) noexcept {
    std::lock_guard<std::mutex> lock(mu_);
    simulate_empty_grasp_ = enabled;
}

bool SimDeskWorld::simulateEmptyGrasp() const noexcept {
    std::lock_guard<std::mutex> lock(mu_);
    return simulate_empty_grasp_;
}

bool SimDeskWorld::forceSlipHeldObject() noexcept {
    std::lock_guard<std::mutex> lock(mu_);
    if (held_object_id_.empty()) {
        return false;
    }
    for (auto& obj : objects_) {
        if (obj.id == held_object_id_) {
            obj.held_by_gripper = false;
            obj.z_mm = 0.0f;
            break;
        }
    }
    held_object_id_.clear();
    arm_state_.gripper_pose.claw_deg = cfg_.empty_closed_claw_feedback_deg;
    arm_state_.servo_pulses[5] = static_cast<int16_t>(
        std::clamp(2048 + static_cast<int>(std::lround(arm_state_.gripper_pose.claw_deg * 11.37f)),
                   500, 3600));
    return true;
}

bool SimDeskWorld::isHoldingObject() const noexcept {
    std::lock_guard<std::mutex> lock(mu_);
    return !held_object_id_.empty();
}

std::string SimDeskWorld::heldObjectId() const {
    std::lock_guard<std::mutex> lock(mu_);
    return held_object_id_;
}

core::ArmStateMsg SimDeskWorld::armState(core::SteadyMs now_ms) const {
    std::lock_guard<std::mutex> lock(mu_);
    core::ArmStateMsg copy = arm_state_;
    if (now_ms > 0) {
        copy.timestamp_ms = now_ms;
    }
    return copy;
}

SimImageBgr SimDeskWorld::renderGlobalFrame(core::SteadyMs now_ms) const {
    algo::HomographyMapper homography_copy;
    std::vector<SimDeskObject> objs_copy;
    std::vector<SimDropSlot> slots_copy;
    core::ArmStateMsg state_copy;
    SimSpotlightState spot_copy;
    std::string held_copy;
    {
        std::lock_guard<std::mutex> lock(mu_);
        homography_copy = homography_;
        objs_copy = objects_;
        slots_copy = drop_slots_;
        state_copy = arm_state_;
        spot_copy = spotlight_;
        held_copy = held_object_id_;
    }
    if (now_ms > 0) {
        state_copy.timestamp_ms = now_ms;
    }

    const int w = std::max(64, cfg_.global_width);
    const int h = std::max(64, cfg_.global_height);
    SimImageBgr img{};
    img.width = w;
    img.height = h;
    img.data.resize(static_cast<std::size_t>(w * h) * 3U, 0U);

    // 1. Perspective-mapped white desk surface + virtual spotlight illumination cone
    const auto& hm = homography_copy.matrix();
    const bool valid_h = homography_copy.isValid();
    const float inv_w = 1.0f / static_cast<float>(w);
    const float inv_h = 1.0f / static_cast<float>(h);
    const float cone_r2 = spot_copy.cone_radius_mm * spot_copy.cone_radius_mm;
    const float spot_gain =
        spot_copy.active ? (static_cast<float>(spot_copy.light_percent) / 100.0f) : 0.0f;

    for (int y = 0; y < h; ++y) {
        uint8_t* row = img.rowPtr(y);
        const double vn = (static_cast<double>(y) + 0.5) * static_cast<double>(inv_h);
        for (int x = 0; x < w; ++x) {
            BgrColor px_col = kBackdropBgr;
            if (valid_h && vn >= 0.255) {
                const double un = (static_cast<double>(x) + 0.5) * static_cast<double>(inv_w);
                const double denom = hm[6] * un + hm[7] * vn + hm[8];
                if (std::fabs(denom) > 1e-7) {
                    const float dx_mm = static_cast<float>((hm[0] * un + hm[1] * vn + hm[2]) / denom);
                    const float dy_mm = static_cast<float>((hm[3] * un + hm[4] * vn + hm[5]) / denom);
                    if (dx_mm >= 105.0f && dx_mm <= 405.0f && dy_mm >= -165.0f && dy_mm <= 165.0f) {
                        const int gx = static_cast<int>(std::floor(dx_mm));
                        const int gy = static_cast<int>(std::floor(dy_mm + 500.0f));
                        const bool on_grid = ((gx % 50) == 0) || ((gy % 50) == 0);
                        px_col = on_grid ? kDeskGridBgr : kDeskSurfaceBgr;

                        if (spot_gain > 0.0f) {
                            const float sx = dx_mm - spot_copy.target_x_mm;
                            const float sy = dy_mm - spot_copy.target_y_mm;
                            const float d2 = sx * sx + sy * sy;
                            if (d2 < cone_r2 * 2.25f) {
                                const float falloff = std::exp(-d2 / std::max(1.0f, cone_r2));
                                const int boost = static_cast<int>(std::lround(28.0f * spot_gain * falloff));
                                px_col.b = clampByte(static_cast<int>(px_col.b) + (boost * 2) / 3);
                                px_col.g = clampByte(static_cast<int>(px_col.g) + boost);
                                px_col.r = clampByte(static_cast<int>(px_col.r) + boost);
                            }
                        }
                    }
                }
            } else if (!valid_h && y >= static_cast<int>(0.26f * static_cast<float>(h))) {
                px_col = kDeskSurfaceBgr;
            }
            uint8_t* p = row + static_cast<std::size_t>(x) * 3U;
            p[0] = px_col.b;
            p[1] = px_col.g;
            p[2] = px_col.r;
        }
    }

    // 2. Drop-zone rings projected via HomographyMapper::mapDeskToNormalized
    if (valid_h) {
        for (const auto& slot : slots_copy) {
            const auto uv = homography_copy.mapDeskToNormalized(slot.x_mm, slot.y_mm);
            if (!uv.has_value()) {
                continue;
            }
            const int sx = static_cast<int>(std::lround(uv->x * static_cast<float>(w)));
            const int sy = static_cast<int>(std::lround(uv->y * static_cast<float>(h)));
            drawCircleOutline(img, sx, sy, 26, kSlotRingBgr, 2);
        }
    }

    // 3. Arm projection (drawn beneath bottles so retract/approach links never bisect bottle blobs)
    if (cfg_.draw_arm_overlay && valid_h) {
        const auto base_uv = homography_copy.mapDeskToNormalized(110.0f, 0.0f);
        const auto tcp_uv = homography_copy.mapDeskToNormalized(
            std::clamp(state_copy.gripper_pose.x_mm, 110.0f, 400.0f),
            std::clamp(state_copy.gripper_pose.y_mm, -160.0f, 160.0f));
        if (base_uv.has_value() && tcp_uv.has_value()) {
            const int bx = static_cast<int>(std::lround(base_uv->x * static_cast<float>(w)));
            const int by = static_cast<int>(std::lround(base_uv->y * static_cast<float>(h)));
            const int tx = static_cast<int>(std::lround(tcp_uv->x * static_cast<float>(w)));
            const int lift_px = static_cast<int>(
                std::lround(std::max(0.0f, state_copy.gripper_pose.z_mm - 105.0f) * 0.14f));
            const int ty = static_cast<int>(std::lround(tcp_uv->y * static_cast<float>(h))) - lift_px;
            drawLine(img, bx, by, tx, ty, kArmLinkBgr, 5);
            drawCircleOutline(img, tx, ty, 12, kArmJointBgr, 2);
        }
    }

    // 4. Desktop bottles sorted back-to-front (smaller X first)
    std::sort(objs_copy.begin(), objs_copy.end(),
              [](const SimDeskObject& a, const SimDeskObject& b) { return a.x_mm < b.x_mm; });

    if (valid_h) {
        for (const auto& obj : objs_copy) {
            const auto uv = homography_copy.mapDeskToNormalized(obj.x_mm, obj.y_mm);
            if (!uv.has_value()) {
                continue;
            }
            const int px_base = static_cast<int>(std::lround(uv->x * static_cast<float>(w)));
            int py_base = static_cast<int>(std::lround(uv->y * static_cast<float>(h)));
            if (obj.held_by_gripper) {
                py_base -= static_cast<int>(std::lround(obj.z_mm * 0.14f));
            }
            const BgrColor bcol = colorForBottle(obj.color);

            if (obj.toppled) {
                // Wide horizontal lying-down bottle (aspect ~2.85 > 2.2 toppled threshold)
                constexpr int kToppledW = 74;
                constexpr int kToppledH = 26;
                const int x0 = px_base - kToppledW / 2;
                const int y0 = py_base - static_cast<int>(std::lround(0.92f * kToppledH));
                fillShadedBottleRect(img, x0, y0, kToppledW, kToppledH, bcol, 8);
            } else {
                // Standing bottle: anchor at by + 0.92 * bh == py_base for <= 1.5mm Homography accuracy
                constexpr int kBottleW = 36;
                constexpr int kBottleH = 50;
                const int x0 = px_base - kBottleW / 2;
                const int y0 = py_base - static_cast<int>(std::lround(0.92f * kBottleH));
                fillShadedBottleRect(img, x0, y0, kBottleW, kBottleH, bcol, 9);
            }
        }
    }

    // 5. Spotlight target reticle
    if (spot_copy.active && valid_h) {
        if (const auto suv =
                homography_copy.mapDeskToNormalized(spot_copy.target_x_mm, spot_copy.target_y_mm)) {
            const int sx = static_cast<int>(std::lround(suv->x * static_cast<float>(w)));
            const int sy = static_cast<int>(std::lround(suv->y * static_cast<float>(h)));
            drawCircleOutline(img, sx, sy, 34, kHudAccentBgr, 2);
        }
    }

    // 6. Top HUD telemetry banner (strictly inside y < 40 << 0.255 * 720)
    if (cfg_.draw_hud) {
        fillRect(img, 0, 0, w, 36, kHudBarBgr);
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(1)
            << "SIM-GLOBAL " << w << "X" << h
            << " | X:" << state_copy.gripper_pose.x_mm
            << " Y:" << state_copy.gripper_pose.y_mm
            << " Z:" << state_copy.gripper_pose.z_mm
            << " C:" << state_copy.gripper_pose.claw_deg
            << " | L:" << static_cast<unsigned>(state_copy.light_percent) << "%"
            << " | HOLD:" << (held_copy.empty() ? "NONE" : held_copy);
        drawText5x7(img, 12, 11, oss.str(), kHudTextBgr, 2);
    }

    return img;
}

SimImageBgr SimDeskWorld::renderWristFrame(core::SteadyMs now_ms) const {
    std::vector<SimDeskObject> objs_copy;
    core::ArmStateMsg state_copy;
    SimSpotlightState spot_copy;
    {
        std::lock_guard<std::mutex> lock(mu_);
        objs_copy = objects_;
        state_copy = arm_state_;
        spot_copy = spotlight_;
    }
    if (now_ms > 0) {
        state_copy.timestamp_ms = now_ms;
    }

    const int w = std::max(64, cfg_.wrist_width);
    const int h = std::max(64, cfg_.wrist_height);
    SimImageBgr img{};
    img.width = w;
    img.height = h;
    img.data.resize(static_cast<std::size_t>(w * h) * 3U, 0U);

    const core::ArmPose& tcp = state_copy.gripper_pose;
    const float dz_mm = std::max(55.0f, tcp.z_mm - 95.0f);
    const float scale_px_per_mm = cfg_.wrist_focal_px / dz_mm;
    const float pitch_delta_rad =
        std::clamp((tcp.pitch_deg - cfg_.nominal_wrist_pitch_deg) * kDegToRad, -0.55f, 0.55f);
    const float focus_x_mm = tcp.x_mm + cfg_.wrist_cam_offset_x_mm + dz_mm * std::tan(pitch_delta_rad);
    const float focus_y_mm = tcp.y_mm + cfg_.wrist_cam_offset_y_mm;
    const float roll_rad = tcp.roll_deg * kDegToRad;
    const float cos_r = std::cos(roll_rad);
    const float sin_r = std::sin(roll_rad);

    // 1. Desk background + moving 40mm reference grid
    fillRect(img, 0, 0, w, h, kDeskSurfaceBgr);
    const float half_w = 0.5f * static_cast<float>(w);
    const float half_h = 0.5f * static_cast<float>(h);

    for (int y = 32; y < h; ++y) {
        uint8_t* row = img.rowPtr(y);
        const float v_px = static_cast<float>(y) - half_h;
        for (int x = 0; x < w; ++x) {
            const float u_px = static_cast<float>(x) - half_w;
            const float rel_u_mm = (u_px * cos_r + v_px * sin_r) / scale_px_per_mm;
            const float rel_v_mm = (-u_px * sin_r + v_px * cos_r) / scale_px_per_mm;
            const float world_y = focus_y_mm - rel_u_mm;
            const float world_x = focus_x_mm - rel_v_mm;

            BgrColor col = kDeskSurfaceBgr;
            if (world_x < 95.0f || world_x > 420.0f || world_y < -180.0f || world_y > 180.0f) {
                col = kBackdropBgr;
            } else {
                const int gx = static_cast<int>(std::floor(world_x));
                const int gy = static_cast<int>(std::floor(world_y + 500.0f));
                if (((gx % 40) == 0) || ((gy % 40) == 0)) {
                    col = kDeskGridBgr;
                }
                if (spot_copy.active) {
                    const float sx = world_x - spot_copy.target_x_mm;
                    const float sy = world_y - spot_copy.target_y_mm;
                    const float d2 = sx * sx + sy * sy;
                    const float r2 = spot_copy.cone_radius_mm * spot_copy.cone_radius_mm;
                    if (d2 < r2 * 2.0f) {
                        const float boost_f = 24.0f *
                                              (static_cast<float>(spot_copy.light_percent) / 100.0f) *
                                              std::exp(-d2 / std::max(1.0f, r2));
                        const int boost = static_cast<int>(std::lround(boost_f));
                        col.b = clampByte(static_cast<int>(col.b) + (boost * 2) / 3);
                        col.g = clampByte(static_cast<int>(col.g) + boost);
                        col.r = clampByte(static_cast<int>(col.r) + boost);
                    }
                }
            }
            uint8_t* p = row + static_cast<std::size_t>(x) * 3U;
            p[0] = col.b;
            p[1] = col.g;
            p[2] = col.r;
        }
    }

    // 2. Render bottles in 6-DOF wrist camera frame (exact IBVS sign alignment)
    for (const auto& obj : objs_copy) {
        const BgrColor bcol = colorForBottle(obj.color);
        if (obj.held_by_gripper) {
            fillShadedEllipse(img, half_w, static_cast<float>(h) * 0.72f, 52.0f, 52.0f, bcol);
            continue;
        }
        const float rel_u_mm = focus_y_mm - obj.y_mm;
        const float rel_v_mm = focus_x_mm - obj.x_mm;
        const float rot_u_mm = rel_u_mm * cos_r - rel_v_mm * sin_r;
        const float rot_v_mm = rel_u_mm * sin_r + rel_v_mm * cos_r;

        const float cx_px = half_w + rot_u_mm * scale_px_per_mm;
        const float cy_px = half_h + rot_v_mm * scale_px_per_mm;
        const float rx_px =
            std::clamp(obj.radius_mm * scale_px_per_mm * (obj.toppled ? 1.55f : 0.72f), 14.0f, 95.0f);
        const float ry_px =
            std::clamp(obj.radius_mm * scale_px_per_mm * (obj.toppled ? 0.62f : 0.72f), 14.0f, 95.0f);

        if (cx_px + rx_px >= 0.0f && cx_px - rx_px < static_cast<float>(w) &&
            cy_px + ry_px >= 32.0f && cy_px - ry_px < static_cast<float>(h)) {
            fillShadedEllipse(img, cx_px, cy_px, rx_px, ry_px, bcol);
        }
    }

    // 3. Gripper finger tips in bottom mask zone (y >= 0.86 * H, safely below gripper_mask_ratio=0.82)
    const float claw_norm = std::clamp((tcp.claw_deg + 50.0f) / 62.0f, 0.0f, 1.0f);
    const int half_gap = static_cast<int>(std::lround(110.0f - 68.0f * claw_norm));
    const int finger_y = static_cast<int>(std::lround(static_cast<float>(h) * 0.87f));
    const int finger_h = h - finger_y;
    const int mid_x = w / 2;
    fillRect(img, mid_x - half_gap - 34, finger_y, 34, finger_h, kArmLinkBgr);
    fillRect(img, mid_x + half_gap, finger_y, 34, finger_h, kArmLinkBgr);

    // 4. Optical center crosshair + top HUD telemetry bar
    const int cx_i = w / 2;
    const int cy_i = h / 2;
    drawLine(img, cx_i - 10, cy_i, cx_i - 4, cy_i, kArmJointBgr, 1);
    drawLine(img, cx_i + 4, cy_i, cx_i + 10, cy_i, kArmJointBgr, 1);
    drawLine(img, cx_i, cy_i - 10, cx_i, cy_i - 4, kArmJointBgr, 1);
    drawLine(img, cx_i, cy_i + 4, cx_i, cy_i + 10, kArmJointBgr, 1);

    if (cfg_.draw_hud) {
        fillRect(img, 0, 0, w, 28, kHudBarBgr);
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(1)
            << "SIM-WRIST " << w << "X" << h
            << " | X:" << tcp.x_mm << " Y:" << tcp.y_mm
            << " Z:" << tcp.z_mm << " C:" << tcp.claw_deg;
        drawText5x7(img, 8, 7, oss.str(), kHudTextBgr, 2);
    }

    return img;
}

#ifdef LUMA_SIM_HAS_OPENCV
cv::Mat SimDeskWorld::renderGlobalMat(core::SteadyMs now_ms) const {
    const SimImageBgr img = renderGlobalFrame(now_ms);
    cv::Mat mat(img.height, img.width, CV_8UC3);
    for (int y = 0; y < img.height; ++y) {
        std::memcpy(mat.ptr(y), img.rowPtr(y), img.strideBytes());
    }
    return mat;
}

cv::Mat SimDeskWorld::renderWristMat(core::SteadyMs now_ms) const {
    const SimImageBgr img = renderWristFrame(now_ms);
    cv::Mat mat(img.height, img.width, CV_8UC3);
    for (int y = 0; y < img.height; ++y) {
        std::memcpy(mat.ptr(y), img.rowPtr(y), img.strideBytes());
    }
    return mat;
}
#endif

void SimDeskWorld::setRecordFramesDir(std::string dir) {
    std::lock_guard<std::mutex> lock(mu_);
    cfg_.record_frames_dir = std::move(dir);
}

void SimDeskWorld::maybeSaveRecordedJpeg(const std::vector<uint8_t>& jpeg_bytes) {
    std::string dir_copy;
    {
        std::lock_guard<std::mutex> lock(mu_);
        dir_copy = cfg_.record_frames_dir;
    }
    if (dir_copy.empty() || jpeg_bytes.empty()) {
        return;
    }
    std::error_code ec;
    std::filesystem::create_directories(dir_copy, ec);
    if (ec) {
        return;
    }
    const uint64_t seq = recorded_frames_.fetch_add(1U, std::memory_order_acq_rel) + 1U;
    char fname[64];
    std::snprintf(fname, sizeof(fname), "frame_%06llu.jpg", static_cast<unsigned long long>(seq));
    const std::filesystem::path out_path = std::filesystem::path(dir_copy) / fname;
    std::ofstream ofs(out_path, std::ios::binary | std::ios::trunc);
    if (ofs.good()) {
        ofs.write(reinterpret_cast<const char*>(jpeg_bytes.data()),
                  static_cast<std::streamsize>(jpeg_bytes.size()));
    }
}

std::vector<uint8_t> SimDeskWorld::renderGlobalJpeg(core::SteadyMs now_ms,
                                                    bool record_if_enabled) {
    std::vector<uint8_t> jpg;
#ifdef LUMA_SIM_HAS_OPENCV
    const cv::Mat mat = renderGlobalMat(now_ms);
    const std::vector<int> params{cv::IMWRITE_JPEG_QUALITY, std::clamp(cfg_.jpeg_quality, 1, 100)};
    (void)cv::imencode(".jpg", mat, jpg, params);
#else
    const SimImageBgr img = renderGlobalFrame(now_ms);
    jpg = encodeBaselineJpeg(img, cfg_.jpeg_quality);
#endif
    if (record_if_enabled) {
        maybeSaveRecordedJpeg(jpg);
    }
    return jpg;
}

std::vector<uint8_t> SimDeskWorld::renderWristJpeg(core::SteadyMs now_ms,
                                                   bool record_if_enabled) {
    std::vector<uint8_t> jpg;
#ifdef LUMA_SIM_HAS_OPENCV
    const cv::Mat mat = renderWristMat(now_ms);
    const std::vector<int> params{cv::IMWRITE_JPEG_QUALITY, std::clamp(cfg_.jpeg_quality, 1, 100)};
    (void)cv::imencode(".jpg", mat, jpg, params);
#else
    const SimImageBgr img = renderWristFrame(now_ms);
    jpg = encodeBaselineJpeg(img, cfg_.jpeg_quality);
#endif
    if (record_if_enabled) {
        maybeSaveRecordedJpeg(jpg);
    }
    return jpg;
}

std::vector<perception::Detection> SimDeskWorld::detectGlobalBottles(
    const std::vector<std::string>& allowed_labels,
    const SimHsvDetectorConfig& det_cfg) const {
    const SimImageBgr frame = renderGlobalFrame();
    const algo::HomographyMapper h = homography();
    const SimHsvDetector detector(det_cfg);
    return detector.detectGlobal(frame, h, true, allowed_labels);
}

std::optional<perception::Detection> SimDeskWorld::detectWristBottle(
    const std::string& expected_label,
    float gripper_mask_ratio,
    const SimHsvDetectorConfig& det_cfg) const {
    const SimImageBgr frame = renderWristFrame();
    const SimHsvDetector detector(det_cfg);
    return detector.detectWrist(frame, gripper_mask_ratio, expected_label);
}

core::DeskObjectsMsg SimDeskWorld::buildGlobalDeskObjectsMsg(core::SteadyMs now_ms,
                                                             uint32_t seq) const {
    const auto dets = detectGlobalBottles();
    return perception::SceneBuilder::buildDeskObjects(
        dets, cfg_.global_width, cfg_.global_height, now_ms, seq, 0U, 0.92f);
}

core::BookOffsetMsg SimDeskWorld::buildWristTargetOffsetMsg(
    core::SteadyMs now_ms,
    uint32_t seq,
    const std::string& expected_label) const {
    std::vector<perception::Detection> dets;
    if (const auto d = detectWristBottle(expected_label)) {
        dets.push_back(*d);
    }
    const std::string target = expected_label.empty() ? std::string("any") : expected_label;
    return perception::SceneBuilder::buildTargetOffset(
        dets, cfg_.wrist_width, cfg_.wrist_height, now_ms, seq, 1U, target);
}

}  // namespace luma::sim
