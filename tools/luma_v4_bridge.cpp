#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "luma/algo/doa_yaw_mapper.hpp"
#include "luma/algo/homography_mapper.hpp"
#include "luma/app/embodied_tool_router.hpp"
#include "luma/core/tcp_json_bridge.hpp"
#include "luma/core/types.hpp"
#include "luma/core/udp_audio_protocol.hpp"
#include "luma/execution/nexarm_driver.hpp"
#include "luma/hal/lcus_relay_light.hpp"
#include "luma/hal/posix_serial_transport.hpp"
#include "luma/perception/aec_engine.hpp"
#include "luma/safety/safety_guard.hpp"
#include "luma/skills/pick_place_skill.hpp"
#include "luma/skills/skill_registry.hpp"

#ifdef LUMA_HAS_ZENOH
#include "luma/core/zenoh_transport_bridge.hpp"
#endif

#ifdef LUMA_ENABLE_RKNPU
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include "luma/perception/desk_bottle_detector.hpp"
#endif

namespace {

volatile std::sig_atomic_t g_stop_signal = 0;

void handleTerminationSignal(int) {
    g_stop_signal = 1;
}

constexpr uint16_t kMinSupplyMv = 10500U;
constexpr float kLowTorqueMaxRadiusMm = luma::execution::NexArmDriver::kLowTorqueFoldbackMaxRadiusMm;
constexpr luma::core::ArmPose kSafeLowTorqueParkPose{135.0f, 0.0f, 180.0f, -35.0f, 0.0f, -30.0f};

// Minimal valid 1x1 baseline JPEG for --mock-hardware / zero-dep CI snap_camera verification.
constexpr uint8_t kSyntheticJpeg1x1[] = {
    0xFF, 0xD8, 0xFF, 0xE0, 0x00, 0x10, 0x4A, 0x46, 0x49, 0x46, 0x00, 0x01, 0x01, 0x01, 0x00, 0x48,
    0x00, 0x48, 0x00, 0x00, 0xFF, 0xDB, 0x00, 0x43, 0x00, 0x08, 0x06, 0x06, 0x07, 0x06, 0x05, 0x08,
    0x07, 0x07, 0x07, 0x09, 0x09, 0x08, 0x0A, 0x0C, 0x14, 0x0D, 0x0C, 0x0B, 0x0B, 0x0C, 0x19, 0x12,
    0x13, 0x0F, 0x14, 0x1D, 0x1A, 0x1F, 0x1E, 0x1D, 0x1A, 0x1C, 0x1C, 0x20, 0x24, 0x2E, 0x27, 0x20,
    0x22, 0x2C, 0x23, 0x1C, 0x1C, 0x28, 0x37, 0x29, 0x2C, 0x30, 0x31, 0x34, 0x34, 0x34, 0x1F, 0x27,
    0x39, 0x3D, 0x38, 0x32, 0x3C, 0x2E, 0x33, 0x34, 0x32, 0xFF, 0xC0, 0x00, 0x0B, 0x08, 0x00, 0x01,
    0x00, 0x01, 0x01, 0x01, 0x11, 0x00, 0xFF, 0xC4, 0x00, 0x14, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x08, 0xFF, 0xC4, 0x00, 0x14,
    0x10, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0xFF, 0xDA, 0x00, 0x08, 0x01, 0x01, 0x00, 0x00, 0x3F, 0x00, 0x7F, 0x00, 0xFF, 0xD9,
};

struct BridgeCliOptions {
    std::string bind_address = "0.0.0.0";
    uint16_t port = 17447;
    uint16_t udp_port = luma::core::kUdpAudioDefaultPort;
    std::string serial_dev = "/dev/luma_nexarm";
    std::string relay_dev = "/dev/luma_relay";
    std::string global_cam = "/dev/video83";
    std::string wrist_cam = "/dev/video81";
    std::string homography_path = "/root/luma-arm/config/desk_homography.cfg";
    std::string record_frames_dir;
    bool execute = false;        // STRICTLY --dry-run by default!
    bool mock_hardware = false;
    bool use_zenoh = false;
    int duration_sec = 0;        // 0 = run until SIGINT/SIGTERM
    int telemetry_period_ms = 250;
    int vision_period_ms = 1000;
};

void printUsage(const char* argv0) {
    std::cout
        << "Usage: " << argv0 << " [options]\n"
        << "  --bind <ip>                 Bind address (default 0.0.0.0)\n"
        << "  --port <port>               TCP JSON-line server port (default 17447)\n"
        << "  --udp-port <port>           UDP LUAU 20ms audio port (default 17448)\n"
        << "  --serial <dev>              NexArm serial device (default /dev/luma_nexarm)\n"
        << "  --relay <dev>               LCUS-1 relay device (default /dev/luma_relay)\n"
        << "  --global-cam <dev>          Global UVC camera (default /dev/video83)\n"
        << "  --wrist-cam <dev>           Wrist UVC camera (default /dev/video81)\n"
        << "  --homography <path>         Desk homography cfg (default /root/luma-arm/config/desk_homography.cfg)\n"
        << "  --dry-run                   Zero-motion mode (DEFAULT)\n"
        << "  --execute                   Unlock physical motion (requires supply_mv>=10500)\n"
        << "  --record-frames-dir <dir>   Save lightweight JPEG frames (NO in-process MP4 encode)\n"
        << "  --duration-sec <n>          Auto-exit after n seconds (0 = infinite)\n"
        << "  --mock-hardware             Run with synthetic hardware state (CI/WSL loopback)\n"
#ifdef LUMA_HAS_ZENOH
        << "  --zenoh                     Use ZenohTransportBridge instead of TcpJsonBridge\n"
#endif
        << "  -h, --help                  Show this help\n";
}

bool parsePortArg(const char* raw, uint16_t& out) {
    if (raw == nullptr || raw[0] == '\0') {
        return false;
    }
    char* end = nullptr;
    const unsigned long val = std::strtoul(raw, &end, 10);
    if (end == raw || *end != '\0' || val > 65535UL) {
        return false;
    }
    out = static_cast<uint16_t>(val);
    return true;
}

bool parseArgs(int argc, char** argv, BridgeCliOptions& opts) {
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto needNext = [&](const char* flag) -> const char* {
            if (i + 1 >= argc) {
                std::cerr << "[ARGS] Missing value for " << flag << "\n";
                return nullptr;
            }
            return argv[++i];
        };

        if (arg == "-h" || arg == "--help") {
            printUsage(argv[0]);
            std::exit(0);
        } else if (arg == "--bind") {
            const char* v = needNext("--bind");
            if (v == nullptr) return false;
            opts.bind_address = v;
        } else if (arg == "--port") {
            const char* v = needNext("--port");
            if (v == nullptr || !parsePortArg(v, opts.port)) {
                std::cerr << "[ARGS] Invalid --port\n";
                return false;
            }
        } else if (arg == "--udp-port") {
            const char* v = needNext("--udp-port");
            if (v == nullptr || !parsePortArg(v, opts.udp_port)) {
                std::cerr << "[ARGS] Invalid --udp-port\n";
                return false;
            }
        } else if (arg == "--serial") {
            const char* v = needNext("--serial");
            if (v == nullptr) return false;
            opts.serial_dev = v;
        } else if (arg == "--relay") {
            const char* v = needNext("--relay");
            if (v == nullptr) return false;
            opts.relay_dev = v;
        } else if (arg == "--global-cam") {
            const char* v = needNext("--global-cam");
            if (v == nullptr) return false;
            opts.global_cam = v;
        } else if (arg == "--wrist-cam") {
            const char* v = needNext("--wrist-cam");
            if (v == nullptr) return false;
            opts.wrist_cam = v;
        } else if (arg == "--homography") {
            const char* v = needNext("--homography");
            if (v == nullptr) return false;
            opts.homography_path = v;
        } else if (arg == "--record-frames-dir") {
            const char* v = needNext("--record-frames-dir");
            if (v == nullptr) return false;
            opts.record_frames_dir = v;
        } else if (arg == "--duration-sec") {
            const char* v = needNext("--duration-sec");
            if (v == nullptr) return false;
            opts.duration_sec = std::max(0, std::atoi(v));
        } else if (arg == "--dry-run") {
            opts.execute = false;
        } else if (arg == "--execute") {
            opts.execute = true;
        } else if (arg == "--mock-hardware") {
            opts.mock_hardware = true;
        } else if (arg == "--zenoh") {
            opts.use_zenoh = true;
        } else {
            std::cerr << "[ARGS] Unknown option: " << arg << "\n";
            return false;
        }
    }
    return true;
}

std::string base64Encode(const uint8_t* data, std::size_t len) {
    static constexpr char kTable[] =
        "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string out;
    out.reserve(((len + 2U) / 3U) * 4U);
    std::size_t i = 0;
    while (i + 3U <= len) {
        const uint32_t triple = (static_cast<uint32_t>(data[i]) << 16U) |
                                (static_cast<uint32_t>(data[i + 1U]) << 8U) |
                                static_cast<uint32_t>(data[i + 2U]);
        out.push_back(kTable[(triple >> 18U) & 0x3FU]);
        out.push_back(kTable[(triple >> 12U) & 0x3FU]);
        out.push_back(kTable[(triple >> 6U) & 0x3FU]);
        out.push_back(kTable[triple & 0x3FU]);
        i += 3U;
    }
    const std::size_t rem = len - i;
    if (rem == 1U) {
        const uint32_t triple = static_cast<uint32_t>(data[i]) << 16U;
        out.push_back(kTable[(triple >> 18U) & 0x3FU]);
        out.push_back(kTable[(triple >> 12U) & 0x3FU]);
        out.push_back('=');
        out.push_back('=');
    } else if (rem == 2U) {
        const uint32_t triple = (static_cast<uint32_t>(data[i]) << 16U) |
                                (static_cast<uint32_t>(data[i + 1U]) << 8U);
        out.push_back(kTable[(triple >> 18U) & 0x3FU]);
        out.push_back(kTable[(triple >> 12U) & 0x3FU]);
        out.push_back(kTable[(triple >> 6U) & 0x3FU]);
        out.push_back('=');
    }
    return out;
}

void saveJpegFrameIfEnabled(const std::string& record_dir,
                            const std::string& prefix,
                            const uint8_t* bytes,
                            std::size_t len,
                            std::atomic<uint64_t>& seq_counter) {
    if (record_dir.empty() || bytes == nullptr || len == 0) {
        return;
    }
    std::error_code ec;
    std::filesystem::create_directories(record_dir, ec);
    if (ec) {
        return;
    }
    const uint64_t idx = seq_counter.fetch_add(1, std::memory_order_relaxed) + 1U;
    (void)prefix;
    char name[64];
    std::snprintf(name, sizeof(name), "frame_%06llu.jpg",
                  static_cast<unsigned long long>(idx));
    const std::filesystem::path out_path = std::filesystem::path(record_dir) / name;
    std::ofstream ofs(out_path, std::ios::binary | std::ios::trunc);
    if (ofs.good()) {
        ofs.write(reinterpret_cast<const char*>(bytes), static_cast<std::streamsize>(len));
    }
}

luma::core::ArmPose clampToLowTorqueZone(luma::core::ArmPose pose,
                                         const luma::safety::SafetyLimits& lim) {
    pose.x_mm = std::clamp(pose.x_mm, lim.x_min_mm, lim.x_max_mm);
    pose.y_mm = std::clamp(pose.y_mm, lim.y_min_mm, lim.y_max_mm);
    pose.z_mm = std::clamp(pose.z_mm, lim.z_min_mm, lim.z_max_mm);
    const float r = luma::safety::SafetyGuard::computeHorizontalRadiusMm(pose.x_mm, pose.y_mm);
    if (r > kLowTorqueMaxRadiusMm && r > 1e-3f) {
        const float scale = kLowTorqueMaxRadiusMm / r;
        pose.x_mm *= scale;
        pose.y_mm *= scale;
        // Raise wrist slightly when projecting spotlight farther than low-torque horizontal cap.
        pose.pitch_deg = std::clamp(pose.pitch_deg + 10.0f, -60.0f, -20.0f);
    }
    if (pose.x_mm < lim.x_min_mm) {
        pose.x_mm = lim.x_min_mm;
    }
    pose.pitch_deg = std::clamp(pose.pitch_deg, lim.pitch_min_deg, lim.pitch_max_deg);
    pose.roll_deg = std::clamp(pose.roll_deg, lim.roll_min_deg, lim.roll_max_deg);
    pose.claw_deg = std::clamp(pose.claw_deg, lim.claw_min_deg, lim.claw_max_deg);
    return pose;
}

std::string serializeArmStateJson(const luma::core::ArmStateMsg& st,
                                  bool dry_run,
                                  uint64_t active_epoch) {
    auto writePose = [](std::ostringstream& oss, const luma::core::ArmPose& p) {
        oss << "{\"x_mm\":" << p.x_mm << ",\"y_mm\":" << p.y_mm << ",\"z_mm\":" << p.z_mm
            << ",\"pitch_deg\":" << p.pitch_deg << ",\"roll_deg\":" << p.roll_deg
            << ",\"claw_deg\":" << p.claw_deg << "}";
    };

    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2);
    oss << "{\"timestamp_ms\":" << st.timestamp_ms << ",\"gripper_pose\":";
    writePose(oss, st.gripper_pose);
    oss << ",\"lamp_pose\":";
    writePose(oss, st.lamp_pose);
    oss << ",\"servo_pulses\":[";
    for (int i = 0; i < 6; ++i) {
        if (i > 0) oss << ",";
        oss << st.servo_pulses[i];
    }
    oss << "],\"servo_temp_c\":[";
    for (int i = 0; i < 6; ++i) {
        if (i > 0) oss << ",";
        oss << st.servo_temp_c[i];
    }
    oss << "],\"supply_mv\":" << st.supply_mv
        << ",\"is_moving\":" << (st.is_moving != 0 ? "true" : "false")
        << ",\"link_ok\":" << (st.link_ok != 0 ? "true" : "false")
        << ",\"light_percent\":" << static_cast<unsigned>(st.light_percent)
        << ",\"privacy_closed\":" << (st.privacy_closed != 0 ? "true" : "false")
        << ",\"dry_run\":" << (dry_run ? "true" : "false")
        << ",\"active_epoch\":" << active_epoch << "}";
    return oss.str();
}

struct DetectedDeskItem {
    float u_norm = 0.5f;
    float v_norm = 0.5f;
    float confidence = 0.0f;
    std::string label;
    bool has_desk_xy = false;
    float x_mm = 0.0f;
    float y_mm = 0.0f;
    float z_mm = 0.0f;
};

std::string serializeDeskObjectsJson(luma::core::SteadyMs ts_ms,
                                     uint32_t seq,
                                     const std::vector<DetectedDeskItem>& items) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(3);
    oss << "{\"timestamp_ms\":" << ts_ms << ",\"seq\":" << seq << ",\"camera_id\":0,\"items\":[";
    for (std::size_t i = 0; i < items.size(); ++i) {
        if (i > 0) oss << ",";
        const auto& it = items[i];
        oss << "{\"u_norm\":" << it.u_norm << ",\"v_norm\":" << it.v_norm
            << ",\"confidence\":" << it.confidence
            << ",\"label\":\"" << luma::core::TcpJsonBridge::escapeJsonString(it.label) << "\"";
        if (it.has_desk_xy) {
            oss << ",\"x_mm\":" << it.x_mm << ",\"y_mm\":" << it.y_mm << ",\"z_mm\":" << it.z_mm;
        }
        oss << "}";
    }
    oss << "]}";
    return oss.str();
}

// ============================================================================
// HardwareController: Exclusive owner of NexArm serial, LCUS-1 relay, and UVC
// cameras inside luma_v4_bridge. Enforces ISS-016 (release UVC before motion),
// ISS-014/015 (R <= 250mm low-torque zone + 0x0B readback), ISS-017 (0x3D
// torque enable before 0x33), and RAII safe parking on teardown.
// ============================================================================
class HardwareController final {
public:
    HardwareController(const BridgeCliOptions& opts, const luma::safety::SafetyGuard& guard)
        : opts_(opts), guard_(guard), park_pose_(kSafeLowTorqueParkPose) {
        state_.timestamp_ms = luma::core::steadyNowMs();
        state_.gripper_pose = park_pose_;
        state_.lamp_pose = park_pose_;
        state_.supply_mv = opts_.mock_hardware ? 12200U : 0U;
        state_.link_ok = opts_.mock_hardware ? 1U : 0U;
    }

    ~HardwareController() {
        safeTeardown();
    }

    HardwareController(const HardwareController&) = delete;
    HardwareController& operator=(const HardwareController&) = delete;

    luma::core::Status init() {
        if (!opts_.homography_path.empty()) {
            luma::algo::HomographyFitStats hstats{};
            const auto hst = homography_.loadFromFile(opts_.homography_path, &hstats);
            if (hst.ok()) {
                std::cout << "[INIT] Loaded homography from " << opts_.homography_path
                          << " (pts=" << hstats.num_points
                          << ", rms=" << std::fixed << std::setprecision(2)
                          << hstats.rms_error_mm << "mm)\n";
            } else {
                std::cout << "[INIT] Homography not loaded (" << opts_.homography_path
                          << "): " << hst.message << "\n";
            }
        }

        if (opts_.mock_hardware) {
            std::cout << "[INIT] Mock hardware active (mode="
                      << (opts_.execute ? "EXECUTE-MOCK" : "DRY-RUN-MOCK") << ")\n";
            return luma::core::Status::Ok();
        }

        // Open NexArm serial exclusively
        arm_transport_ = std::make_unique<luma::hal::PosixSerialTransport>(opts_.serial_dev, 1000000U);
        driver_ = std::make_unique<luma::execution::NexArmDriver>(*arm_transport_, guard_);
        const auto conn_st = driver_->connect();
        if (!conn_st.ok()) {
            if (opts_.execute) {
                return luma::core::Status::Error(
                    conn_st.code, "Required --execute serial connect failed: " + conn_st.message);
            }
            std::cout << "[WARN] Serial " << opts_.serial_dev
                      << " unavailable in --dry-run mode (" << conn_st.message
                      << "); continuing with cached telemetry\n";
            driver_.reset();
            arm_transport_.reset();
        } else {
            uint16_t mv = 0;
            if (driver_->getBatteryVoltageMv(mv, 1000).ok()) {
                state_.supply_mv = mv;
                std::cout << "[INIT] NexArm supply_mv=" << mv << " mV\n";
            }
            if (opts_.execute && state_.supply_mv < kMinSupplyMv) {
                return luma::core::Status::Error(
                    luma::core::ErrorCode::kSafetyViolation,
                    "Supply voltage below 10500 mV safety threshold (" +
                        std::to_string(state_.supply_mv) + " mV)");
            }

            luma::core::ArmStateMsg cur{};
            if (driver_->getCurrentState(cur, 1000).ok()) {
                cur.supply_mv = state_.supply_mv;
                cur.link_ok = 1;
                state_ = cur;
                const float r = luma::safety::SafetyGuard::computeHorizontalRadiusMm(
                    cur.gripper_pose.x_mm, cur.gripper_pose.y_mm);
                if (guard_.validatePose(cur.gripper_pose, 1000).ok() &&
                    r <= kLowTorqueMaxRadiusMm) {
                    park_pose_ = cur.gripper_pose;
                }
                std::cout << "[INIT] Initial pose X=" << cur.gripper_pose.x_mm
                          << " Y=" << cur.gripper_pose.y_mm << " Z=" << cur.gripper_pose.z_mm
                          << " (park_pose X=" << park_pose_.x_mm << " Y=" << park_pose_.y_mm
                          << " Z=" << park_pose_.z_mm << ")\n";
            }
        }

        // Open LCUS-1 relay exclusively (never actuate on init)
        auto relay_serial =
            std::make_shared<luma::hal::PosixSerialTransport>(opts_.relay_dev, 9600U);
        if (relay_serial->open().ok()) {
            relay_ = std::make_unique<luma::hal::LcusRelayLight>(relay_serial);
            std::cout << "[INIT] LCUS-1 relay opened at " << opts_.relay_dev << "\n";
        } else {
            std::cout << "[WARN] Relay " << opts_.relay_dev
                      << " unavailable; lamp state will be simulated\n";
        }
        return luma::core::Status::Ok();
    }

    void safeTeardown() noexcept {
        if (torn_down_.exchange(true, std::memory_order_acq_rel)) {
            return;
        }
        std::lock_guard<std::mutex> lock(hw_mu_);
        if (opts_.execute && !opts_.mock_hardware) {
            if (relay_) {
                (void)relay_->setOn(false, true);
                state_.light_percent = 0;
            }
            if (driver_ && driver_->isConnected()) {
                const luma::core::ArmPose safe_park =
                    guard_.validatePose(park_pose_, 1200).ok() ? park_pose_ : kSafeLowTorqueParkPose;
                std::cout << "[TEARDOWN] Smoothly parking arm to low-torque pose ("
                          << safe_park.x_mm << ", " << safe_park.y_mm << ", " << safe_park.z_mm
                          << ")\n";
                if (driver_->foldbackToSafePose(safe_park, 1200).ok()) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(1300));
                    luma::core::ArmStateMsg rd{};
                    (void)driver_->getCurrentState(rd, 1000);
                }
            }
        }
        if (driver_) {
            driver_->disconnect();
        }
    }

    luma::core::ArmStateMsg pollArmState() {
        std::lock_guard<std::mutex> lock(hw_mu_);
        if (!opts_.mock_hardware && driver_ && driver_->isConnected()) {
            luma::core::ArmStateMsg rd{};
            if (driver_->getCurrentState(rd, 400).ok()) {
                rd.supply_mv = state_.supply_mv;
                rd.light_percent = state_.light_percent;
                rd.link_ok = 1;
                state_ = rd;
            }
            const auto now = luma::core::steadyNowMs();
            if (now - last_voltage_poll_ms_ >= 5000) {
                uint16_t mv = 0;
                if (driver_->getBatteryVoltageMv(mv, 400).ok()) {
                    state_.supply_mv = mv;
                    last_voltage_poll_ms_ = now;
                }
            }
        } else {
            state_.timestamp_ms = luma::core::steadyNowMs();
        }
        return state_;
    }

    luma::core::Status expressState(const std::string& gesture,
                                    uint8_t light_pct,
                                    bool has_yaw,
                                    float yaw_deg) {
        std::lock_guard<std::mutex> lock(hw_mu_);
        if (gesture == "lamp_set") {
            return setLightLocked(light_pct);
        }
        if (gesture == "lamp_breathe") {
            const uint8_t target = (light_pct > 0U) ? light_pct : 75U;
            if (opts_.execute && !opts_.mock_hardware && relay_) {
                (void)relay_->setOn(true, true);
                std::this_thread::sleep_for(std::chrono::milliseconds(180));
                (void)relay_->setOn(false, true);
                std::this_thread::sleep_for(std::chrono::milliseconds(160));
                (void)relay_->setPercent(target, true);
            }
            state_.light_percent = target;
            return luma::core::Status::Ok();
        }
        if (gesture == "sleep_park") {
            (void)setLightLocked(0);
            return movePoseLocked(park_pose_, 1200U, "sleep_park");
        }
        if (gesture == "double_nod") {
            luma::core::ArmPose base = clampToLowTorqueZone(state_.gripper_pose, guard_.limits());
            if (!guard_.validatePose(base, 500U).ok()) {
                base = park_pose_;
            }
            luma::core::ArmPose down = base;
            down.pitch_deg = std::clamp(base.pitch_deg - 8.0f, guard_.limits().pitch_min_deg,
                                        guard_.limits().pitch_max_deg);
            const auto st1 = movePoseLocked(down, 350U, "double_nod_down1");
            if (!st1.ok()) return st1;
            const auto st2 = movePoseLocked(base, 350U, "double_nod_up1");
            if (!st2.ok()) return st2;
            const auto st3 = movePoseLocked(down, 350U, "double_nod_down2");
            if (!st3.ok()) return st3;
            return movePoseLocked(base, 350U, "double_nod_up2");
        }
        if (gesture == "look_at_speaker") {
            const float desired_yaw = has_yaw ? yaw_deg : 0.0f;
            const float safe_yaw = std::clamp(desired_yaw, guard_.limits().id1_min_deg,
                                              guard_.limits().id1_max_deg);
            const int16_t target_pulse = luma::algo::DoaYawMapper::yawDegToPulse(safe_yaw);
            const auto vst = guard_.validateSingleServo(1U, target_pulse, 800U);
            if (!vst.ok()) {
                return vst;
            }
            if (!opts_.execute || opts_.mock_hardware || !driver_) {
                state_.servo_pulses[0] = target_pulse;
                state_.timestamp_ms = luma::core::steadyNowMs();
                return luma::core::Status::Ok();
            }
            // Enforce R <= 250mm before yaw turn (ISS-015)
            const float r = luma::safety::SafetyGuard::computeHorizontalRadiusMm(
                state_.gripper_pose.x_mm, state_.gripper_pose.y_mm);
            if (r > kLowTorqueMaxRadiusMm) {
                const luma::core::ArmPose folded =
                    clampToLowTorqueZone(state_.gripper_pose, guard_.limits());
                const auto fst = driver_->foldbackToSafePose(folded, 1000U);
                if (!fst.ok()) return fst;
                std::this_thread::sleep_for(std::chrono::milliseconds(1100));
            }
            // ISS-017: 0x3D torque enable before single servo 0x33
            if (!torque_enabled_) {
                const auto tst = driver_->setTorque(true);
                if (!tst.ok()) return tst;
                torque_enabled_ = true;
                std::this_thread::sleep_for(std::chrono::milliseconds(120));
            }
            const auto mst = driver_->moveSingleServo(1U, target_pulse, 800U);
            if (!mst.ok()) return mst;
            std::this_thread::sleep_for(std::chrono::milliseconds(950));
            luma::core::ArmStateMsg rd{};
            if (driver_->getCurrentState(rd, 1000).ok()) {
                rd.supply_mv = state_.supply_mv;
                rd.light_percent = state_.light_percent;
                rd.link_ok = 1;
                state_ = rd;
            }
            return luma::core::Status::Ok();
        }
        return luma::core::Status::Error(luma::core::ErrorCode::kInvalidArg,
                                         "Unsupported gesture: " + gesture);
    }

    luma::core::Status spotlightPoint(float x_mm,
                                      float y_mm,
                                      float z_mm,
                                      uint8_t light_pct,
                                      uint32_t /*ttl_ms*/) {
        std::lock_guard<std::mutex> lock(hw_mu_);
        luma::core::ArmPose target{};
        target.x_mm = x_mm;
        target.y_mm = y_mm;
        target.z_mm = z_mm;
        target.pitch_deg = -45.0f;
        target.roll_deg = 0.0f;
        target.claw_deg = -45.0f;

        // First validate raw requested pose against SafetyGuard (defense-in-depth).
        const auto raw_st = guard_.validatePose(target, 900U);
        if (!raw_st.ok()) {
            return raw_st;
        }
        // Then clamp into low-torque zone (R <= 250mm) for physical actuation.
        const luma::core::ArmPose safe_target = clampToLowTorqueZone(target, guard_.limits());
        const auto mv_st = movePoseLocked(safe_target, 900U, "spotlight_point");
        if (!mv_st.ok()) {
            return mv_st;
        }
        return setLightLocked(light_pct > 0U ? light_pct : 85U);
    }

    void spotlightRelease() {
        std::lock_guard<std::mutex> lock(hw_mu_);
        (void)setLightLocked(0);
        (void)movePoseLocked(park_pose_, 1000U, "spotlight_release_park");
    }

    luma::core::Status runSkill(const std::string& skill) {
        std::lock_guard<std::mutex> lock(hw_mu_);
        if (skill == "stop") {
            (void)setLightLocked(0);
            if (opts_.execute && !opts_.mock_hardware && driver_ && driver_->isConnected()) {
                (void)driver_->setTorque(false);
                torque_enabled_ = false;
            }
            return luma::core::Status::Ok();
        }
        if (skill == "home") {
            return movePoseLocked(park_pose_, 1200U, "run_skill_home");
        }
        if (skill == "tidy_desk" || skill == "reading_assist") {
            std::cout << "[SKILL] Accepted status/dry-run request for skill=" << skill << "\n";
            return luma::core::Status::Ok();
        }
        return luma::core::Status::Error(luma::core::ErrorCode::kInvalidArg,
                                         "Unknown skill: " + skill);
    }

    // Per ISS-016: opens UVC camera on demand, grabs 1 frame, encodes JPEG, and
    // IMMEDIATELY releases the UVC device before returning so serial motion never
    // shares the USB Hub with an active UVC stream.
    std::string snapCameraBase64(const std::string& camera) {
        std::lock_guard<std::mutex> lock(hw_mu_);
        std::vector<uint8_t> jpeg_bytes;

#ifdef LUMA_ENABLE_RKNPU
        if (!opts_.mock_hardware) {
            const std::string& dev = (camera == "wrist") ? opts_.wrist_cam : opts_.global_cam;
            cv::VideoCapture cap;
            if (cap.open(dev, cv::CAP_V4L2)) {
                cap.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
                cap.set(cv::CAP_PROP_BUFFERSIZE, 1.0);
                cap.set(cv::CAP_PROP_FRAME_WIDTH, 1280.0);
                cap.set(cv::CAP_PROP_FRAME_HEIGHT, 720.0);
                cv::Mat frame;
                for (int warmup = 0; warmup < 3; ++warmup) {
                    (void)cap.read(frame);
                }
                cap.release();  // Immediately release UVC before any arm motion (ISS-016)
                if (!frame.empty()) {
                    const std::vector<int> params{cv::IMWRITE_JPEG_QUALITY, 80};
                    (void)cv::imencode(".jpg", frame, jpeg_bytes, params);
                }
            }
        }
#else
        (void)camera;
#endif

        if (jpeg_bytes.empty()) {
            jpeg_bytes.assign(std::begin(kSyntheticJpeg1x1), std::end(kSyntheticJpeg1x1));
        }

        saveJpegFrameIfEnabled(opts_.record_frames_dir, "snap_" + camera, jpeg_bytes.data(),
                               jpeg_bytes.size(), frame_save_seq_);
        return base64Encode(jpeg_bytes.data(), jpeg_bytes.size());
    }

    std::vector<DetectedDeskItem> detectDeskObjects() {
        std::vector<DetectedDeskItem> items;
        std::lock_guard<std::mutex> lock(hw_mu_);
        if (opts_.mock_hardware) {
            return items;
        }
#ifdef LUMA_ENABLE_RKNPU
        if (!homography_.isValid()) {
            return items;
        }
        cv::VideoCapture cap;
        if (!cap.open(opts_.global_cam, cv::CAP_V4L2)) {
            return items;
        }
        cap.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
        cap.set(cv::CAP_PROP_BUFFERSIZE, 1.0);
        cap.set(cv::CAP_PROP_FRAME_WIDTH, 1280.0);
        cap.set(cv::CAP_PROP_FRAME_HEIGHT, 720.0);
        cv::Mat frame;
        const bool ok = cap.read(frame) && !frame.empty();
        cap.release();  // Always release immediately (ISS-016)
        if (!ok) {
            return items;
        }

        if (!opts_.record_frames_dir.empty()) {
            std::vector<uint8_t> jpg;
            const std::vector<int> params{cv::IMWRITE_JPEG_QUALITY, 75};
            if (cv::imencode(".jpg", frame, jpg, params)) {
                saveJpegFrameIfEnabled(opts_.record_frames_dir, "global", jpg.data(), jpg.size(),
                                       frame_save_seq_);
            }
        }

        const std::vector<luma::perception::Detection> empty_yolo;
        const auto dets = bottle_detector_.detectGlobal(frame, homography_, empty_yolo);
        const float inv_w = 1.0f / static_cast<float>(std::max(1, frame.cols));
        const float inv_h = 1.0f / static_cast<float>(std::max(1, frame.rows));
        for (const auto& d : dets) {
            DetectedDeskItem item{};
            item.u_norm = (d.x1 + d.x2) * 0.5f * inv_w;
            item.v_norm = (d.y1 + 0.92f * (d.y2 - d.y1)) * inv_h;
            item.confidence = d.confidence;
            item.label = d.label;
            if (const auto pt = homography_.mapNormalizedToDesk(item.u_norm, item.v_norm)) {
                item.has_desk_xy = true;
                item.x_mm = pt->x;
                item.y_mm = pt->y;
                item.z_mm = 0.0f;
            }
            items.push_back(std::move(item));
        }
#endif
        return items;
    }

private:
    luma::core::Status setLightLocked(uint8_t pct) {
        const uint8_t clamped = std::min<uint8_t>(pct, 100U);
        if (opts_.execute && !opts_.mock_hardware && relay_) {
            const auto st = relay_->setPercent(clamped, false);
            if (!st.ok()) {
                return st;
            }
        }
        state_.light_percent = clamped;
        return luma::core::Status::Ok();
    }

    luma::core::Status movePoseLocked(const luma::core::ArmPose& target,
                                      uint16_t duration_ms,
                                      const char* tag) {
        const uint16_t safe_dur = std::max<uint16_t>(duration_ms, guard_.limits().min_duration_ms);
        const auto vst = guard_.validatePose(target, safe_dur);
        if (!vst.ok()) {
            return vst;
        }
        const float r = luma::safety::SafetyGuard::computeHorizontalRadiusMm(target.x_mm,
                                                                             target.y_mm);
        if (r > kLowTorqueMaxRadiusMm + 0.5f) {
            return luma::core::Status::Error(
                luma::core::ErrorCode::kSafetyViolation,
                "Target exceeds low-torque radius cap (250mm)");
        }

        if (!opts_.execute || opts_.mock_hardware || !driver_ || !driver_->isConnected()) {
            state_.gripper_pose = target;
            state_.lamp_pose = target;
            state_.servo_pulses[0] = luma::algo::DoaYawMapper::yawDegToPulse(
                luma::safety::SafetyGuard::computeBaseYawDeg(target.x_mm, target.y_mm));
            state_.timestamp_ms = luma::core::steadyNowMs();
            std::cout << "[" << tag << "] [DRY] X=" << target.x_mm << " Y=" << target.y_mm
                      << " Z=" << target.z_mm << " Pitch=" << target.pitch_deg << "\n";
            return luma::core::Status::Ok();
        }

        state_.is_moving = 1;
        const auto mst = driver_->moveToPose(target, safe_dur);
        if (!mst.ok()) {
            state_.is_moving = 0;
            return mst;
        }
        torque_enabled_ = true;
        std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(safe_dur) + 200));

        // Mandatory 0x0B closed-loop readback check (ISS-014)
        luma::core::ArmStateMsg rd{};
        const auto rbst = driver_->verifyPoseReadback(target, rd, 1000);
        state_.is_moving = 0;
        if (rbst.ok()) {
            rd.supply_mv = state_.supply_mv;
            rd.light_percent = state_.light_percent;
            rd.link_ok = 1;
            state_ = rd;
        } else {
            std::cerr << "[WARN] " << tag << " 0x0B readback check: " << rbst.message << "\n";
        }
        return rbst;
    }

    BridgeCliOptions opts_;
    luma::safety::SafetyGuard guard_;
    luma::algo::HomographyMapper homography_;
#ifdef LUMA_ENABLE_RKNPU
    luma::perception::DeskBottleDetector bottle_detector_;
#endif
    std::unique_ptr<luma::hal::PosixSerialTransport> arm_transport_;
    std::unique_ptr<luma::execution::NexArmDriver> driver_;
    std::unique_ptr<luma::hal::LcusRelayLight> relay_;

    std::mutex hw_mu_;
    luma::core::ArmPose park_pose_;
    luma::core::ArmStateMsg state_{};
    luma::core::SteadyMs last_voltage_poll_ms_ = 0;
    bool torque_enabled_ = false;
    std::atomic<bool> torn_down_{false};
    std::atomic<uint64_t> frame_save_seq_{0};
};

// ============================================================================
// Non-blocking 20ms "LUAU" UDP Audio Receiver/Echo Loop (:17448)
// Uses udp_audio_protocol.hpp + PassthroughAecEngine (2x10ms split) +
// AdaptiveJitterBuffer (instant <20ms kBargeInFlush -> luma/v3/telemetry/audio).
// ============================================================================
class UdpAudioBridgeLoop final {
public:
    UdpAudioBridgeLoop(const std::string& bind_address,
                       uint16_t udp_port,
                       luma::core::ITransportBridge& bridge)
        : bind_address_(bind_address), udp_port_(udp_port), bridge_(bridge), jitter_buf_(2U, 16U) {}

    ~UdpAudioBridgeLoop() {
        stop();
    }

    luma::core::Status start() {
        sock_fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
        if (sock_fd_ < 0) {
            return luma::core::Status::Error(luma::core::ErrorCode::kIoError,
                                             "UDP audio socket() failed");
        }
        const int reuse = 1;
        (void)::setsockopt(sock_fd_, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
        const int flags = ::fcntl(sock_fd_, F_GETFL, 0);
        if (flags >= 0) {
            (void)::fcntl(sock_fd_, F_SETFL, flags | O_NONBLOCK);
        }

        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_port = htons(udp_port_);
        if (bind_address_.empty() || bind_address_ == "0.0.0.0") {
            addr.sin_addr.s_addr = htonl(INADDR_ANY);
        } else if (::inet_pton(AF_INET, bind_address_.c_str(), &addr.sin_addr) != 1) {
            ::close(sock_fd_);
            sock_fd_ = -1;
            return luma::core::Status::Error(luma::core::ErrorCode::kInvalidArg,
                                             "Invalid UDP bind address");
        }

        if (::bind(sock_fd_, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) != 0) {
            ::close(sock_fd_);
            sock_fd_ = -1;
            return luma::core::Status::Error(luma::core::ErrorCode::kIoError,
                                             "UDP audio bind() failed");
        }

        stop_flag_.store(false, std::memory_order_release);
        thread_ = std::thread([this]() { runLoop(); });
        return luma::core::Status::Ok();
    }

    void stop() noexcept {
        stop_flag_.store(true, std::memory_order_release);
        if (thread_.joinable()) {
            thread_.join();
        }
        if (sock_fd_ >= 0) {
            ::close(sock_fd_);
            sock_fd_ = -1;
        }
    }

private:
    void runLoop() {
        uint8_t rx_buf[2048];
        std::vector<int16_t> playback_frame;
        std::vector<int16_t> near_frame(luma::perception::kAecFrameSamples20ms, 0);
        std::vector<int16_t> clean_frame(luma::perception::kAecFrameSamples20ms, 0);
        uint32_t tx_seq = 1U;
        sockaddr_in last_peer{};
        bool has_peer = false;
        auto next_tick = std::chrono::steady_clock::now() + std::chrono::milliseconds(20);

        while (!stop_flag_.load(std::memory_order_acquire)) {
            pollfd pfd{sock_fd_, POLLIN, 0};
            const int rc = ::poll(&pfd, 1, 5);
            if (rc > 0 && (pfd.revents & POLLIN) != 0) {
                while (true) {
                    sockaddr_in peer{};
                    socklen_t peer_len = sizeof(peer);
                    const ssize_t n =
                        ::recvfrom(sock_fd_, rx_buf, sizeof(rx_buf), 0,
                                   reinterpret_cast<sockaddr*>(&peer), &peer_len);
                    if (n < 0) {
                        break;
                    }
                    luma::core::UdpAudioFrameHeader hdr{};
                    if (!luma::core::decodeUdpAudioHeader(rx_buf, static_cast<std::size_t>(n),
                                                          hdr)) {
                        continue;
                    }
                    last_peer = peer;
                    has_peer = true;
                    ++packets_received_;

                    if ((hdr.flags & luma::core::kUdpAudioFlagBargeInFlush) != 0U) {
                        const auto t0 = std::chrono::steady_clock::now();
                        const std::size_t flushed = jitter_buf_.flush();
                        const auto t1 = std::chrono::steady_clock::now();
                        const double flush_ms =
                            std::chrono::duration<double, std::milli>(t1 - t0).count();
                        const auto jb_stats = jitter_buf_.stats();

                        std::ostringstream oss;
                        oss << std::fixed << std::setprecision(3);
                        oss << "{\"timestamp_ms\":" << luma::core::steadyNowMs()
                            << ",\"event\":\"barge_in_flush\""
                            << ",\"flush_latency_ms\":" << flush_ms
                            << ",\"flushed_frames\":" << flushed
                            << ",\"total_flushes\":" << jb_stats.flushes
                            << ",\"packets_received\":" << packets_received_
                            << ",\"aec_backend\":\"" << aec_.backendName() << "\"}";
                        const std::string json = oss.str();

                        luma::core::TelemetryEnvelope env{};
                        env.key_expr = "luma/v3/telemetry/audio";
                        env.qos = luma::core::TransportQos::kBlockRealtime;
                        env.timestamp_ms = luma::core::steadyNowMs();
                        env.payload.assign(json.begin(), json.end());
                        (void)bridge_.publishTelemetry(env);
                        continue;
                    }

                    const std::size_t avail_bytes =
                        static_cast<std::size_t>(n) - luma::core::kUdpAudioHeaderBytes;
                    const std::size_t copy_bytes =
                        std::min<std::size_t>(avail_bytes, hdr.payload_bytes);
                    const std::size_t sample_count = copy_bytes / 2U;
                    std::vector<int16_t> pcm(luma::perception::kAecFrameSamples20ms, 0);
                    const std::size_t to_decode =
                        std::min<std::size_t>(sample_count, pcm.size());
                    const uint8_t* pay = rx_buf + luma::core::kUdpAudioHeaderBytes;
                    for (std::size_t i = 0; i < to_decode; ++i) {
                        pcm[i] = static_cast<int16_t>(luma::core::readLe16(pay + i * 2U));
                    }
                    jitter_buf_.push(hdr.seq, std::move(pcm));
                }
            }

            const auto now = std::chrono::steady_clock::now();
            if (now >= next_tick) {
                next_tick = now + std::chrono::milliseconds(20);
                if (jitter_buf_.popNext(playback_frame, luma::perception::kAecFrameSamples20ms)) {
                    aec_.pushFarEndReference(playback_frame.data(), playback_frame.size());
                    (void)aec_.process20ms(near_frame.data(), clean_frame.data(),
                                           clean_frame.size());

                    if (has_peer) {
                        constexpr std::size_t kPcmBytes =
                            luma::perception::kAecFrameSamples20ms * 2U;
                        uint8_t tx_buf[luma::core::kUdpAudioHeaderBytes + kPcmBytes];
                        luma::core::UdpAudioFrameHeader tx_hdr{};
                        tx_hdr.flags = luma::core::kUdpAudioFlagSilence;
                        tx_hdr.channels = 1U;
                        tx_hdr.seq = tx_seq++;
                        tx_hdr.sample_rate = 16000U;
                        tx_hdr.timestamp_ms = static_cast<uint64_t>(luma::core::steadyNowMs());
                        tx_hdr.payload_bytes = static_cast<uint16_t>(kPcmBytes);
                        if (luma::core::encodeUdpAudioHeader(tx_hdr, tx_buf, sizeof(tx_buf))) {
                            uint8_t* dst = tx_buf + luma::core::kUdpAudioHeaderBytes;
                            for (std::size_t i = 0; i < clean_frame.size(); ++i) {
                                luma::core::writeLe16(dst + i * 2U,
                                                      static_cast<uint16_t>(clean_frame[i]));
                            }
                            const ssize_t ignored = ::sendto(
                                sock_fd_, tx_buf, sizeof(tx_buf), MSG_NOSIGNAL,
                                reinterpret_cast<const sockaddr*>(&last_peer), sizeof(last_peer));
                            (void)ignored;
                        }
                    }
                }
            }
        }
    }

    std::string bind_address_;
    uint16_t udp_port_;
    luma::core::ITransportBridge& bridge_;
    int sock_fd_ = -1;
    std::atomic<bool> stop_flag_{false};
    std::thread thread_;
    luma::perception::PassthroughAecEngine aec_;
    luma::perception::AdaptiveJitterBuffer jitter_buf_;
    uint64_t packets_received_ = 0;
};

}  // namespace

int main(int argc, char** argv) {
    BridgeCliOptions opts{};
    if (!parseArgs(argc, argv, opts)) {
        printUsage(argv[0]);
        return 2;
    }

    std::signal(SIGINT, handleTerminationSignal);
    std::signal(SIGTERM, handleTerminationSignal);
    std::signal(SIGPIPE, SIG_IGN);

    std::cout << "[LUMA-V4-BRIDGE] Starting (mode="
              << (opts.execute ? "EXECUTE" : "DRY-RUN")
              << ", tcp=" << opts.bind_address << ":" << opts.port
              << ", udp=" << opts.bind_address << ":" << opts.udp_port
              << ", mock=" << (opts.mock_hardware ? "true" : "false") << ")\n";

    luma::safety::SafetyGuard guard;
    luma::skills::SkillRegistry registry;
    (void)registry.registerSkill(std::make_unique<luma::skills::PickPlaceSkill>(guard));

    HardwareController hw(opts, guard);
    if (const auto hst = hw.init(); !hst.ok()) {
        std::cerr << "[FATAL] HardwareController init failed: " << hst.message << "\n";
        return 1;
    }

    std::unique_ptr<luma::core::ITransportBridge> bridge;
#ifdef LUMA_HAS_ZENOH
    if (opts.use_zenoh) {
        bridge = std::make_unique<luma::core::ZenohTransportBridge>();
    }
#endif
    luma::core::TcpJsonBridge* tcp_bridge_raw = nullptr;
    if (!bridge) {
        luma::core::TcpJsonBridgeConfig bcfg{};
        bcfg.bind_address = opts.bind_address;
        bcfg.port = opts.port;
        auto tcp_bridge = std::make_unique<luma::core::TcpJsonBridge>(bcfg);
        tcp_bridge_raw = tcp_bridge.get();
        bridge = std::move(tcp_bridge);
    }

    if (const auto bst = bridge->open(); !bst.ok()) {
        std::cerr << "[FATAL] Transport bridge open failed: " << bst.message << "\n";
        return 1;
    }
    bridge->setActiveEpoch(1U);

    luma::app::EmbodiedToolCallbacks callbacks{};
    callbacks.is_holding_object = [&registry]() { return registry.isHoldingObject(); };
    callbacks.on_express_state_ex = [&hw](const std::string& gesture, uint8_t light_pct,
                                          bool has_yaw, float yaw_deg) {
        return hw.expressState(gesture, light_pct, has_yaw, yaw_deg);
    };
    callbacks.on_snap_camera = [&hw](const std::string& camera) {
        return hw.snapCameraBase64(camera);
    };
    callbacks.on_spotlight_point = [&hw](float x_mm, float y_mm, float z_mm, uint8_t light_pct,
                                         uint32_t ttl_ms) {
        return hw.spotlightPoint(x_mm, y_mm, z_mm, light_pct, ttl_ms);
    };
    callbacks.on_spotlight_release = [&hw]() { hw.spotlightRelease(); };
    callbacks.on_run_skill = [&hw](const std::string& skill) { return hw.runSkill(skill); };

    luma::app::EmbodiedToolRouter router(*bridge, guard, std::move(callbacks));
    if (const auto rst = router.registerAll(); !rst.ok()) {
        std::cerr << "[FATAL] EmbodiedToolRouter registerAll failed: " << rst.message << "\n";
        bridge->close();
        return 1;
    }

    UdpAudioBridgeLoop udp_loop(opts.bind_address, opts.udp_port, *bridge);
    if (const auto ust = udp_loop.start(); !ust.ok()) {
        std::cerr << "[FATAL] UDP audio bridge start failed: " << ust.message << "\n";
        bridge->close();
        return 1;
    }

    if (tcp_bridge_raw != nullptr) {
        std::cout << "[READY] TcpJsonBridge listening on " << opts.bind_address << ":"
                  << tcp_bridge_raw->boundPort() << ", UDP audio on :" << opts.udp_port << "\n"
                  << std::flush;
    } else {
        std::cout << "[READY] ZenohTransportBridge open, UDP audio on :" << opts.udp_port << "\n"
                  << std::flush;
    }

    const luma::core::SteadyMs start_ms = luma::core::steadyNowMs();
    luma::core::SteadyMs next_arm_pub_ms = start_ms;
    luma::core::SteadyMs next_vision_pub_ms = start_ms;
    uint32_t desk_seq = 0;

    while (g_stop_signal == 0) {
        const luma::core::SteadyMs now_ms = luma::core::steadyNowMs();
        if (opts.duration_sec > 0 &&
            (now_ms - start_ms) >= static_cast<luma::core::SteadyMs>(opts.duration_sec) * 1000) {
            std::cout << "[EXIT] Reached --duration-sec=" << opts.duration_sec << "\n";
            break;
        }

        // Tick spotlight_point ttl_ms lease auto-park
        (void)router.tick(now_ms);

        // Periodic arm_state telemetry
        if (now_ms >= next_arm_pub_ms) {
            next_arm_pub_ms = now_ms + opts.telemetry_period_ms;
            const auto arm_state = hw.pollArmState();
            const std::string json =
                serializeArmStateJson(arm_state, !opts.execute, bridge->activeEpoch());
            luma::core::TelemetryEnvelope env{};
            env.key_expr = "luma/v3/telemetry/arm_state";
            env.qos = luma::core::TransportQos::kDropTelemetry;
            env.timestamp_ms = now_ms;
            env.payload.assign(json.begin(), json.end());
            (void)bridge->publishTelemetry(env);
        }

        // Periodic desk_objects telemetry
        if (now_ms >= next_vision_pub_ms) {
            next_vision_pub_ms = now_ms + opts.vision_period_ms;
            const auto items = hw.detectDeskObjects();
            const std::string json = serializeDeskObjectsJson(now_ms, ++desk_seq, items);
            luma::core::TelemetryEnvelope env{};
            env.key_expr = "luma/v3/telemetry/desk_objects";
            env.qos = luma::core::TransportQos::kDropTelemetry;
            env.timestamp_ms = now_ms;
            env.payload.assign(json.begin(), json.end());
            (void)bridge->publishTelemetry(env);
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    udp_loop.stop();
    bridge->close();
    hw.safeTeardown();
    std::cout << "[SHUTDOWN] luma_v4_bridge stopped cleanly\n";
    return 0;
}
