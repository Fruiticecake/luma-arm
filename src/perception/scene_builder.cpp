#include "luma/perception/vision_types.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>

namespace luma::perception {

namespace {

bool isValidBox(const Detection& det) noexcept {
    return std::isfinite(det.confidence) && std::isfinite(det.x1) && std::isfinite(det.y1) &&
           std::isfinite(det.x2) && std::isfinite(det.y2) && det.x2 >= det.x1 && det.y2 >= det.y1;
}

}  // namespace

core::SceneStateMsg SceneBuilder::buildSceneState(const std::vector<Detection>& dets,
                                                  core::SteadyMs now_ms,
                                                  uint8_t camera_id) noexcept {
    core::SceneStateMsg msg{};
    msg.timestamp_ms = now_ms;
    msg.camera_id = camera_id;

    for (const auto& det : dets) {
        if (det.label == "person" || det.class_id == 0) {
            msg.has_person = 1;
        } else if (det.label == "book" || det.class_id == 73) {
            msg.has_book = 1;
        } else if (det.label == "cell phone" || det.class_id == 67) {
            msg.has_phone = 1;
        }
    }

    return msg;
}

core::BookOffsetMsg SceneBuilder::buildTargetOffset(const std::vector<Detection>& dets,
                                                    int img_w,
                                                    int img_h,
                                                    core::SteadyMs now_ms,
                                                    uint32_t seq,
                                                    uint8_t camera_id,
                                                    const std::string& target_label) noexcept {
    core::BookOffsetMsg msg{};
    msg.timestamp_ms = now_ms;
    msg.seq = seq;
    msg.camera_id = camera_id;
    msg.valid = 0;

    if (img_w <= 0 || img_h <= 0) {
        return msg;
    }

    const Detection* best = nullptr;
    for (const auto& det : dets) {
        if (!isValidBox(det)) {
            continue;
        }
        const bool match = (target_label == "any") || (det.label == target_label);
        if (!match) {
            continue;
        }
        if (best == nullptr || det.confidence > best->confidence) {
            best = &det;
        }
    }

    if (best == nullptr) {
        return msg;
    }

    const float w_f = static_cast<float>(img_w);
    const float h_f = static_cast<float>(img_h);
    const float cx = 0.5f * (best->x1 + best->x2);
    const float cy = 0.5f * (best->y1 + best->y2);
    const float box_area = (best->x2 - best->x1) * (best->y2 - best->y1);
    const float img_area = w_f * h_f;

    msg.dx_norm = std::clamp((cx / w_f - 0.5f) * 2.0f, -1.0f, 1.0f);
    msg.dy_norm = std::clamp((cy / h_f - 0.5f) * 2.0f, -1.0f, 1.0f);
    msg.area_ratio = std::clamp(box_area / img_area, 0.0f, 1.0f);
    msg.confidence = std::clamp(best->confidence, 0.0f, 1.0f);
    msg.valid = 1;
    return msg;
}

core::BookOffsetMsg SceneBuilder::buildMultiLabelTargetOffset(
    const std::vector<Detection>& dets,
    int img_w,
    int img_h,
    core::SteadyMs now_ms,
    uint32_t seq,
    uint8_t camera_id,
    const std::vector<std::string>& allowed_labels) noexcept {
    core::BookOffsetMsg msg{};
    msg.timestamp_ms = now_ms;
    msg.seq = seq;
    msg.camera_id = camera_id;
    msg.valid = 0;

    if (img_w <= 0 || img_h <= 0) {
        return msg;
    }

    const Detection* best = nullptr;
    for (const auto& det : dets) {
        if (!isValidBox(det)) {
            continue;
        }
        const bool match = allowed_labels.empty() ||
                           std::find(allowed_labels.begin(), allowed_labels.end(), det.label) !=
                               allowed_labels.end();
        if (!match) {
            continue;
        }
        if (best == nullptr || det.confidence > best->confidence) {
            best = &det;
        }
    }

    if (best == nullptr) {
        return msg;
    }

    const float w_f = static_cast<float>(img_w);
    const float h_f = static_cast<float>(img_h);
    const float cx = 0.5f * (best->x1 + best->x2);
    const float cy = 0.5f * (best->y1 + best->y2);
    const float box_area = (best->x2 - best->x1) * (best->y2 - best->y1);
    const float img_area = w_f * h_f;

    msg.dx_norm = std::clamp((cx / w_f - 0.5f) * 2.0f, -1.0f, 1.0f);
    msg.dy_norm = std::clamp((cy / h_f - 0.5f) * 2.0f, -1.0f, 1.0f);
    msg.area_ratio = std::clamp(box_area / img_area, 0.0f, 1.0f);
    msg.confidence = std::clamp(best->confidence, 0.0f, 1.0f);
    msg.valid = 1;
    return msg;
}

core::DeskObjectsMsg SceneBuilder::buildDeskObjects(const std::vector<Detection>& dets,
                                                    int img_w,
                                                    int img_h,
                                                    core::SteadyMs now_ms,
                                                    uint32_t seq,
                                                    uint8_t camera_id,
                                                    float anchor_y_ratio) noexcept {
    core::DeskObjectsMsg msg{};
    msg.timestamp_ms = now_ms;
    msg.seq = seq;
    msg.camera_id = camera_id;
    msg.count = 0;

    if (img_w <= 0 || img_h <= 0 || dets.empty()) {
        return msg;
    }

    const float clamped_anchor =
        std::isfinite(anchor_y_ratio) ? std::clamp(anchor_y_ratio, 0.0f, 1.0f) : 0.92f;
    const float w_f = static_cast<float>(img_w);
    const float h_f = static_cast<float>(img_h);

    std::array<const Detection*, core::kMaxDeskObjects> top{};
    std::size_t top_n = 0;

    for (const auto& det : dets) {
        if (!isValidBox(det) || det.label.empty()) {
            continue;
        }
        if (top_n < core::kMaxDeskObjects) {
            top[top_n++] = &det;
        } else {
            // 替换当前最低置信度条目，保持零堆分配（noexcept）
            std::size_t min_idx = 0;
            for (std::size_t i = 1; i < top_n; ++i) {
                if (top[i]->confidence < top[min_idx]->confidence) {
                    min_idx = i;
                }
            }
            if (det.confidence > top[min_idx]->confidence) {
                top[min_idx] = &det;
            }
        }
    }

    std::sort(top.begin(), top.begin() + static_cast<std::ptrdiff_t>(top_n),
              [](const Detection* a, const Detection* b) {
                  return a->confidence > b->confidence;
              });

    for (std::size_t i = 0; i < top_n; ++i) {
        const Detection& d = *top[i];
        core::DeskObjectEntry& entry = msg.items[i];
        const float bw = d.x2 - d.x1;
        const float bh = d.y2 - d.y1;
        const float cx = 0.5f * (d.x1 + d.x2);
        const float ay = d.y1 + clamped_anchor * bh;
        entry.u_norm = std::clamp(cx / w_f, 0.0f, 1.0f);
        entry.v_norm = std::clamp(ay / h_f, 0.0f, 1.0f);
        entry.confidence = std::clamp(d.confidence, 0.0f, 1.0f);
        entry.aspect_ratio = (bh > 1e-3f && bw > 0.0f) ? (bw / bh) : 0.0f;
        const std::size_t n = std::min(d.label.size(), sizeof(entry.label) - 1);
        std::memcpy(entry.label, d.label.data(), n);
        entry.label[n] = '\0';
    }
    msg.count = static_cast<uint8_t>(top_n);
    return msg;
}

LightVerifyMetrics evaluateLightChange(const uint8_t* luma_before,
                                       const uint8_t* luma_after,
                                       std::size_t num_pixels,
                                       float min_delta_mean,
                                       float min_delta_p95) noexcept {
    LightVerifyMetrics m{};
    if (luma_before == nullptr || luma_after == nullptr || num_pixels == 0) {
        return m;
    }

    auto computeStats = [num_pixels](const uint8_t* buf, float& out_mean, float& out_p95) {
        std::array<uint64_t, 256> hist{};
        uint64_t sum = 0;
        for (std::size_t i = 0; i < num_pixels; ++i) {
            const uint8_t v = buf[i];
            sum += v;
            ++hist[v];
        }
        out_mean = static_cast<float>(static_cast<double>(sum) / static_cast<double>(num_pixels));

        const uint64_t target_rank = (static_cast<uint64_t>(num_pixels) * 95ULL + 99ULL) / 100ULL;
        uint64_t acc = 0;
        out_p95 = 0.0f;
        for (std::size_t b = 0; b < 256; ++b) {
            acc += hist[b];
            if (acc >= target_rank) {
                out_p95 = static_cast<float>(b);
                break;
            }
        }
    };

    computeStats(luma_before, m.mean_before, m.p95_before);
    computeStats(luma_after, m.mean_after, m.p95_after);
    m.delta_mean = m.mean_after - m.mean_before;
    m.delta_p95 = m.p95_after - m.p95_before;
    m.confirmed_on = (m.delta_mean >= min_delta_mean) || (m.delta_p95 >= min_delta_p95);
    return m;
}

}  // namespace luma::perception
