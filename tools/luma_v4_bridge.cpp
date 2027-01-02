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
#include <condition_variable>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <filesystem>
#include <fstream>
#include <functional>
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
#include "luma/app/v4_bridge_skill_runtime.hpp"
#include "luma/core/board_discovery.hpp"
#include "luma/core/tcp_json_bridge.hpp"
#include "luma/core/types.hpp"
#include "luma/core/udp_audio_protocol.hpp"
#include "luma/execution/nexarm_driver.hpp"
#include "luma/hal/audio_device.hpp"
#include "luma/hal/lcus_relay_light.hpp"
#include "luma/hal/posix_serial_transport.hpp"
#include "luma/perception/aec_engine.hpp"
#include "luma/perception/kws_engine.hpp"
#include "luma/perception/linggou_doa_protocol.hpp"
#include "luma/perception/linggou_doa_source.hpp"
#include "luma/perception/sim_near_end_injector.hpp"
#include "luma/safety/night_guard.hpp"
#include "luma/safety/safety_guard.hpp"
#include "luma/sim/sim_desk_world.hpp"
#include "luma/skills/pick_place_skill.hpp"
#include "luma/skills/skill_registry.hpp"

#ifdef LUMA_HAS_SHERPA_ONNX
#include "luma/perception/sherpa_kws_engine.hpp"
#endif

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
    uint16_t discovery_port = luma::core::kBoardDiscoveryDefaultPort;
    bool discovery_port_explicit = false;
    std::string serial_dev = "/dev/luma_nexarm";
    std::string relay_dev = "/dev/luma_relay";
    std::string global_cam = "/dev/video83";
    std::string wrist_cam = "/dev/video81";
    std::string homography_path = "/root/luma-arm/config/desk_homography.cfg";
    std::string capture_alsa = "hw:CARD=L6Microphone,DEV=0";
    std::string playback_alsa = "plughw:CARD=Device,DEV=0";
    std::string doa_serial = "/dev/luma_doa";
    std::string doa_config_path = "/root/luma-arm/config/doa_calibration.cfg";
    std::string kws_model_dir = "/opt/luma/models/kws-zh-en-chunk8";
    std::string kws_keywords_path = "/opt/luma/models/kws-zh-en-chunk8/luma_keywords.txt";
    std::string aec_mode = "echo-guard";
    int init_beam = -1;          // -1 = 360-deg omnidirectional wake search (auto-locks speaker beam)
    float kws_gain = 1.0f;
    std::string record_frames_dir;
    bool execute = false;        // STRICTLY --dry-run by default!
    bool sim_silent = false;
    bool mock_hardware = false;
    bool disable_audio_hw = false;
    bool allow_self_wake = false;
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
        << "  --discovery-port <port>     UDP zero-config board discovery port (default 17449)\n"
        << "  --serial <dev>              NexArm serial device (default /dev/luma_nexarm)\n"
        << "  --relay <dev>               LCUS-1 relay device (default /dev/luma_relay)\n"
        << "  --global-cam <dev>          Global UVC camera (default /dev/video83)\n"
        << "  --wrist-cam <dev>           Wrist UVC camera (default /dev/video81)\n"
        << "  --homography <path>         Desk homography cfg (default /root/luma-arm/config/desk_homography.cfg)\n"
        << "  --capture-alsa <dev>        R1 6-mic ALSA capture device (default hw:CARD=L6Microphone,DEV=0)\n"
        << "  --playback-alsa <dev>       Speaker ALSA playback device (default plughw:CARD=Device,DEV=0)\n"
        << "  --doa-serial <dev>          Linggou R1 DOA serial device (default /dev/luma_doa)\n"
        << "  --doa-config <path>         DOA calibration cfg (default /root/luma-arm/config/doa_calibration.cfg)\n"
        << "  --kws-model-dir <dir>       Offline sherpa-onnx KWS dir for local emergency stop\n"
        << "  --kws-keywords <path>       Offline KWS keywords file\n"
        << "  --kws-gain <float>          KWS input gain multiplier (default 1.0)\n"
        << "  --init-beam <-1|0..5>       Force manual R1 beam on startup (-1=360-deg wake auto-beam, default -1)\n"
        << "  --aec-mode <mode>           echo-guard (default) | passthrough\n"
        << "  --no-audio-hw               Disable ALSA/DOA/KWS hardware opening (use synthetic zero-PCM)\n"
        << "  --allow-self-wake           Allow R1 DOA wake while playback speaker is active\n"
        << "  --dry-run                   Zero-motion mode (DEFAULT)\n"
        << "  --execute                   Unlock physical motion (requires supply_mv>=10500)\n"
        << "  --record-frames-dir <dir>   Save lightweight JPEG frames (NO in-process MP4 encode)\n"
        << "  --duration-sec <n>          Auto-exit after n seconds (0 = infinite)\n"
        << "  --sim-silent                Zero-hardware silent simulation mode (NightGuard quarantine)\n"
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
        } else if (arg == "--discovery-port") {
            const char* v = needNext("--discovery-port");
            if (v == nullptr || !parsePortArg(v, opts.discovery_port)) {
                std::cerr << "[ARGS] Invalid --discovery-port\n";
                return false;
            }
            opts.discovery_port_explicit = true;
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
        } else if (arg == "--capture-alsa") {
            const char* v = needNext("--capture-alsa");
            if (v == nullptr) return false;
            opts.capture_alsa = v;
        } else if (arg == "--playback-alsa") {
            const char* v = needNext("--playback-alsa");
            if (v == nullptr) return false;
            opts.playback_alsa = v;
        } else if (arg == "--doa-serial") {
            const char* v = needNext("--doa-serial");
            if (v == nullptr) return false;
            opts.doa_serial = v;
        } else if (arg == "--doa-config") {
            const char* v = needNext("--doa-config");
            if (v == nullptr) return false;
            opts.doa_config_path = v;
        } else if (arg == "--kws-model-dir") {
            const char* v = needNext("--kws-model-dir");
            if (v == nullptr) return false;
            opts.kws_model_dir = v;
        } else if (arg == "--kws-keywords") {
            const char* v = needNext("--kws-keywords");
            if (v == nullptr) return false;
            opts.kws_keywords_path = v;
        } else if (arg == "--kws-gain") {
            const char* v = needNext("--kws-gain");
            if (v == nullptr) return false;
            opts.kws_gain = std::max(0.1f, static_cast<float>(std::atof(v)));
        } else if (arg == "--init-beam") {
            const char* v = needNext("--init-beam");
            if (v == nullptr) return false;
            opts.init_beam = std::clamp(std::atoi(v), -1, 5);
        } else if (arg == "--aec-mode") {
            const char* v = needNext("--aec-mode");
            if (v == nullptr) return false;
            opts.aec_mode = v;
        } else if (arg == "--no-audio-hw") {
            opts.disable_audio_hw = true;
        } else if (arg == "--allow-self-wake") {
            opts.allow_self_wake = true;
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
        } else if (arg == "--sim-silent") {
            opts.sim_silent = true;
            opts.mock_hardware = true;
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
                                  uint64_t active_epoch,
                                  const luma::app::V4BridgeSkillSnapshot* skill_snap = nullptr) {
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
        << ",\"active_epoch\":" << active_epoch;
    if (skill_snap != nullptr) {
        oss << ",\"active_skill\":\""
            << luma::core::TcpJsonBridge::escapeJsonString(skill_snap->active_skill) << "\""
            << ",\"skill_state\":\""
            << luma::core::TcpJsonBridge::escapeJsonString(skill_snap->skill_state) << "\""
            << ",\"holding_object\":" << (skill_snap->is_holding_object ? "true" : "false");
    }
    oss << "}";
    return oss.str();
}

struct DetectedDeskItem {
    float u_norm = 0.5f;
    float v_norm = 0.5f;
    float confidence = 0.0f;
    float aspect_ratio = 0.0f;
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
    HardwareController(const BridgeCliOptions& opts,
                       const luma::safety::SafetyGuard& guard,
                       std::shared_ptr<luma::sim::SimDeskWorld> sim_world = nullptr)
        : opts_(opts),
          guard_(guard),
          sim_world_(std::move(sim_world)),
          park_pose_(kSafeLowTorqueParkPose) {
        state_.timestamp_ms = luma::core::steadyNowMs();
        state_.gripper_pose = park_pose_;
        state_.lamp_pose = park_pose_;
        state_.supply_mv = (opts_.mock_hardware || sim_world_ != nullptr) ? 12200U : 0U;
        state_.link_ok = (opts_.mock_hardware || sim_world_ != nullptr) ? 1U : 0U;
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

        if (opts_.mock_hardware || opts_.sim_silent || luma::safety::NightGuard::isActive()) {
            state_.supply_mv = 12200U;
            state_.link_ok = 1U;
            if (sim_world_ != nullptr && homography_.isValid()) {
                sim_world_->setHomography(homography_);
            } else if (sim_world_ != nullptr) {
                homography_ = sim_world_->homography();
            }
            std::cout << "[INIT] Mock/Sim-Silent hardware active (mode="
                      << (opts_.sim_silent || luma::safety::NightGuard::isActive()
                              ? "SIM-SILENT"
                              : (opts_.execute ? "EXECUTE-MOCK" : "DRY-RUN-MOCK"))
                      << ", digital_twin=" << (sim_world_ != nullptr ? "SimDeskWorld" : "none")
                      << ")\n";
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

#ifdef LUMA_ENABLE_RKNPU
        if (!opts_.mock_hardware && !opts_.global_cam.empty()) {
            cam_stop_.store(false, std::memory_order_release);
            cam_thread_ = std::thread([this]() { runGlobalCamLoop(); });
        }
#endif
        return luma::core::Status::Ok();
    }

    void safeTeardown(bool holding_object = false) noexcept {
        if (torn_down_.exchange(true, std::memory_order_acq_rel)) {
            return;
        }
#ifdef LUMA_ENABLE_RKNPU
        cam_stop_.store(true, std::memory_order_release);
        if (cam_thread_.joinable()) {
            cam_thread_.join();
        }
        {
            std::lock_guard<std::mutex> cam_lock(cam_mu_);
            if (global_cap_.isOpened()) {
                global_cap_.release();
            }
        }
#endif
        std::lock_guard<std::mutex> lock(hw_mu_);
        if (opts_.execute && !opts_.mock_hardware) {
            if (relay_) {
                (void)relay_->setOn(false, true);
                state_.light_percent = 0;
            }
            if (!holding_object && driver_ && driver_->isConnected()) {
                const luma::core::ArmPose safe_park = resolveSafeParkPoseLocked();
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

    luma::algo::HomographyMapper homography() const {
        if (sim_world_ != nullptr) {
            return sim_world_->homography();
        }
        std::lock_guard<std::mutex> lock(hw_mu_);
        return homography_;
    }

    luma::core::ArmStateMsg pollArmState() {
        if (sim_world_ != nullptr) {
            const auto sim_st = sim_world_->armState(luma::core::steadyNowMs());
            std::lock_guard<std::mutex> lock(hw_mu_);
            state_ = sim_st;
            return state_;
        }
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
            if (sim_world_ != nullptr) {
                sim_world_->setLightPercent(target);
            }
            state_.light_percent = target;
            return luma::core::Status::Ok();
        }
        if (gesture == "sleep_park") {
            (void)setLightLocked(0);
            if (sim_world_ != nullptr) {
                sim_world_->clearSpotlight();
            }
            return movePoseLocked(park_pose_, 1200U, "sleep_park", true);
        }
        if (gesture == "double_nod") {
            if (sim_world_ != nullptr) {
                state_ = sim_world_->armState();
            }
            luma::core::ArmPose base = clampToLowTorqueZone(state_.gripper_pose, guard_.limits());
            if (!guard_.validatePose(base, 500U).ok()) {
                base = park_pose_;
            }
            luma::core::ArmPose down = base;
            down.pitch_deg = std::clamp(base.pitch_deg - 8.0f, guard_.limits().pitch_min_deg,
                                        guard_.limits().pitch_max_deg);
            const auto st1 = movePoseLocked(down, 350U, "double_nod_down1", true);
            if (!st1.ok()) return st1;
            const auto st2 = movePoseLocked(base, 350U, "double_nod_up1", true);
            if (!st2.ok()) return st2;
            const auto st3 = movePoseLocked(down, 350U, "double_nod_down2", true);
            if (!st3.ok()) return st3;
            return movePoseLocked(base, 350U, "double_nod_up2", true);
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
            if (sim_world_ != nullptr) {
                luma::core::SkillCmdMsg yaw_cmd{};
                yaw_cmd.action = luma::core::SkillAction::kLookAtYaw;
                yaw_cmd.target_yaw_deg = safe_yaw;
                const auto sst = sim_world_->stepSkillCommand(yaw_cmd, luma::core::steadyNowMs());
                state_ = sim_world_->armState();
                return sst;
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
        const auto mv_st = movePoseLocked(safe_target, 900U, "spotlight_point", true);
        if (!mv_st.ok()) {
            return mv_st;
        }
        const uint8_t eff_light = (light_pct > 0U) ? light_pct : 85U;
        const auto lst = setLightLocked(eff_light);
        if (sim_world_ != nullptr) {
            sim_world_->setSpotlight(x_mm, y_mm, eff_light);
            state_ = sim_world_->armState();
        }
        return lst;
    }

    void spotlightRelease(bool is_holding = false) {
        std::lock_guard<std::mutex> lock(hw_mu_);
        (void)setLightLocked(0);
        if (sim_world_ != nullptr) {
            sim_world_->clearSpotlight();
        }
        if (!is_holding) {
            (void)movePoseLocked(resolveSafeParkPoseLocked(), 1000U, "spotlight_release_park", true);
        }
    }

    float currentYawDeg() const {
        if (sim_world_ != nullptr) {
            return luma::algo::DoaYawMapper::pulseToYawDeg(sim_world_->armState().servo_pulses[0]);
        }
        std::lock_guard<std::mutex> lock(hw_mu_);
        return luma::algo::DoaYawMapper::pulseToYawDeg(state_.servo_pulses[0]);
    }

    // Claw-preserving holding emergency stop: turns off lamp, NEVER disables torque,
    // and NEVER moves to park_pose_ (which would open claw to -30 deg and drop held object).
    luma::core::Status emergencyStopHolding(const luma::core::ArmPose& hold_pose,
                                            luma::core::SteadyMs now_ms) {
        std::lock_guard<std::mutex> lock(hw_mu_);
        (void)setLightLocked(0);
        if (sim_world_ != nullptr) {
            sim_world_->clearSpotlight();
            luma::core::SkillCmdMsg stop_cmd{};
            stop_cmd.issued_ms = now_ms;
            stop_cmd.action = luma::core::SkillAction::kStop;
            const auto st = sim_world_->stepSkillCommand(stop_cmd, now_ms);
            state_ = sim_world_->armState(now_ms);
            return st;
        }
        state_.is_moving = 0;
        state_.gripper_pose.claw_deg = hold_pose.claw_deg;
        state_.lamp_pose.claw_deg = hold_pose.claw_deg;
        state_.timestamp_ms = now_ms;
        if (opts_.execute && !opts_.mock_hardware && driver_ && driver_->isConnected()) {
            // Hold current spatial pose with preserved closed claw_deg (keep torque ON!).
            luma::core::ArmPose hover = state_.gripper_pose;
            hover.claw_deg = hold_pose.claw_deg;
            if (guard_.validatePose(hover, 400U).ok()) {
                (void)driver_->moveToPose(hover, 400U);
            }
        }
        return luma::core::Status::Ok();
    }

    // Drop-proof idle emergency stop: NEVER disables servo torque while elevated (ISS-015).
    // Immediately turns off lamp and smoothly parks to the calibrated low-torque pose.
    luma::core::Status emergencyStopIdle(const char* tag) {
        std::lock_guard<std::mutex> lock(hw_mu_);
        return emergencyStopLocked(tag);
    }

    luma::core::Status executeSkillCmd(const luma::core::SkillCmdMsg& cmd,
                                       luma::core::SteadyMs now_ms,
                                       luma::core::ArmPose& out_actual_pose) {
        if (sim_world_ != nullptr) {
            const auto st = sim_world_->stepSkillCommand(cmd, now_ms);
            const auto sim_st = sim_world_->armState(now_ms);
            {
                std::lock_guard<std::mutex> lock(hw_mu_);
                state_ = sim_st;
            }
            out_actual_pose = sim_st.gripper_pose;
            return st;
        }

        std::lock_guard<std::mutex> lock(hw_mu_);
        luma::core::Status st = luma::core::Status::Ok();
        switch (cmd.action) {
            case luma::core::SkillAction::kMovePose:
                // Transient skill motions use full SafetyGuard reach envelope (R <= 420mm).
                st = movePoseLocked(cmd.target_pose, cmd.duration_ms, "skill_move", false);
                break;
            case luma::core::SkillAction::kHome:
                st = movePoseLocked(resolveSafeParkPoseLocked(), 1200U, "skill_home", true);
                break;
            case luma::core::SkillAction::kLookAtYaw: {
                const float safe_yaw = std::clamp(cmd.target_yaw_deg, guard_.limits().id1_min_deg,
                                                  guard_.limits().id1_max_deg);
                const int16_t pulse = luma::algo::DoaYawMapper::yawDegToPulse(safe_yaw);
                st = guard_.validateSingleServo(1U, pulse, 800U);
                if (st.ok()) {
                    if (opts_.execute && !opts_.mock_hardware && driver_ && driver_->isConnected()) {
                        if (!torque_enabled_ && driver_->setTorque(true).ok()) {
                            torque_enabled_ = true;
                        }
                        st = driver_->moveSingleServo(1U, pulse, 800U);
                        std::this_thread::sleep_for(std::chrono::milliseconds(850));
                        luma::core::ArmStateMsg rd{};
                        if (driver_->getCurrentState(rd, 800).ok()) {
                            rd.supply_mv = state_.supply_mv;
                            rd.light_percent = state_.light_percent;
                            rd.link_ok = 1;
                            state_ = rd;
                        }
                    } else {
                        state_.servo_pulses[0] = pulse;
                        state_.timestamp_ms = now_ms;
                    }
                }
                break;
            }
            case luma::core::SkillAction::kSetLightPwm:
                st = setLightLocked(cmd.light_percent);
                break;
            case luma::core::SkillAction::kStop:
            case luma::core::SkillAction::kEmergencyTorqueOff:
                state_.is_moving = 0;
                state_.timestamp_ms = now_ms;
                break;
            default:
                state_.timestamp_ms = now_ms;
                break;
        }
        out_actual_pose = state_.gripper_pose;
        return st;
    }

    // Decoupled from hw_mu_ so V4L2 camera I/O never blocks emergencyStop or arm telemetry.
    // Enforces DualCameraMux (ISS-014): releases persistent global UVC stream before wrist snap.
    std::string snapCameraBase64(const std::string& camera) {
        if (sim_world_ != nullptr) {
            const auto now_ms = luma::core::steadyNowMs();
            const std::vector<uint8_t> sim_jpg =
                (camera == "wrist")
                    ? sim_world_->renderWristJpeg(now_ms, /*record_if_enabled=*/false)
                    : sim_world_->renderGlobalJpeg(now_ms, /*record_if_enabled=*/false);
            return base64Encode(sim_jpg.data(), sim_jpg.size());
        }

        std::vector<uint8_t> jpeg_bytes;
        bool captured_real_global = false;

#ifdef LUMA_ENABLE_RKNPU
        if (!opts_.mock_hardware && !opts_.sim_silent && !luma::safety::NightGuard::isActive()) {
            if (camera == "wrist") {
                if (luma::safety::NightGuard::validateDeviceOpen(opts_.wrist_cam).ok()) {
                    std::lock_guard<std::mutex> cam_lock(cam_mu_);
                    if (global_cap_.isOpened()) {
                        global_cap_.release();
                    }
                    cv::VideoCapture cap;
                    if (cap.open(opts_.wrist_cam, cv::CAP_V4L2)) {
                        cap.set(cv::CAP_PROP_BUFFERSIZE, 1.0);
                        cap.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
                        cap.set(cv::CAP_PROP_FRAME_WIDTH, 640.0);
                        cap.set(cv::CAP_PROP_FRAME_HEIGHT, 480.0);
                        cv::Mat frame;
                        for (int warmup = 0; warmup < 3; ++warmup) {
                            (void)cap.read(frame);
                        }
                        cap.release();
                        if (!frame.empty()) {
                            const std::vector<int> params{cv::IMWRITE_JPEG_QUALITY, 80};
                            (void)cv::imencode(".jpg", frame, jpeg_bytes, params);
                        }
                    }
                }
            } else {
                cv::Mat cached;
                {
                    std::lock_guard<std::mutex> dlock(desk_items_mu_);
                    if (!latest_global_frame_.empty()) {
                        cached = latest_global_frame_.clone();
                    }
                }
                if (!cached.empty()) {
                    const std::vector<int> params{cv::IMWRITE_JPEG_QUALITY, 80};
                    if (cv::imencode(".jpg", cached, jpeg_bytes, params)) {
                        captured_real_global = true;
                    }
                }
            }
        }
#else
        (void)camera;
#endif

        if (jpeg_bytes.empty()) {
            jpeg_bytes.assign(std::begin(kSyntheticJpeg1x1), std::end(kSyntheticJpeg1x1));
        }

        if (captured_real_global) {
            saveJpegFrameIfEnabled(opts_.record_frames_dir, "snap_global", jpeg_bytes.data(),
                                   jpeg_bytes.size(), frame_save_seq_);
        }
        return base64Encode(jpeg_bytes.data(), jpeg_bytes.size());
    }

    std::vector<DetectedDeskItem> detectDeskObjects(bool /*run_detection*/ = true) {
        if (sim_world_ != nullptr) {
            const auto dets = sim_world_->detectGlobalBottles();
            const auto h = sim_world_->homography();
            const float inv_w =
                1.0f / static_cast<float>(std::max(1, sim_world_->config().global_width));
            const float inv_h =
                1.0f / static_cast<float>(std::max(1, sim_world_->config().global_height));
            std::vector<DetectedDeskItem> out;
            out.reserve(dets.size());
            for (const auto& d : dets) {
                DetectedDeskItem item{};
                item.u_norm = (d.x1 + d.x2) * 0.5f * inv_w;
                item.v_norm = (d.y1 + 0.92f * (d.y2 - d.y1)) * inv_h;
                item.confidence = d.confidence;
                const float bw = d.x2 - d.x1;
                const float bh = d.y2 - d.y1;
                item.aspect_ratio = (bh > 1e-3f && bw > 0.0f) ? (bw / bh) : 0.0f;
                item.label = d.label;
                if (const auto pt = h.mapNormalizedToDesk(item.u_norm, item.v_norm)) {
                    item.has_desk_xy = true;
                    item.x_mm = pt->x;
                    item.y_mm = pt->y;
                    item.z_mm = 0.0f;
                }
                out.push_back(std::move(item));
            }
            return out;
        }
        if (opts_.mock_hardware) {
            return {};
        }
#ifdef LUMA_ENABLE_RKNPU
        std::lock_guard<std::mutex> dlock(desk_items_mu_);
        return latest_desk_items_;
#else
        return {};
#endif
    }

    luma::core::DeskObjectsMsg buildDeskObjectsMsg(luma::core::SteadyMs now_ms, uint32_t seq) {
        if (sim_world_ != nullptr) {
            return sim_world_->buildGlobalDeskObjectsMsg(now_ms, seq);
        }
        luma::core::DeskObjectsMsg msg{};
        msg.timestamp_ms = now_ms;
        msg.seq = seq;
        msg.camera_id = 0U;
        const auto items = detectDeskObjects();
        const std::size_t n = std::min<std::size_t>(items.size(), luma::core::kMaxDeskObjects);
        msg.count = static_cast<uint8_t>(n);
        for (std::size_t i = 0; i < n; ++i) {
            auto& dst = msg.items[i];
            dst.u_norm = items[i].u_norm;
            dst.v_norm = items[i].v_norm;
            dst.confidence = items[i].confidence;
            dst.aspect_ratio = items[i].aspect_ratio;
            const std::size_t len = std::min(items[i].label.size(), sizeof(dst.label) - 1U);
            std::memcpy(dst.label, items[i].label.data(), len);
            dst.label[len] = '\0';
        }
        return msg;
    }

private:
#ifdef LUMA_ENABLE_RKNPU
    bool ensureGlobalCamOpenLocked() {
        if (torn_down_.load(std::memory_order_acquire) ||
            cam_stop_.load(std::memory_order_acquire) || opts_.global_cam.empty() ||
            opts_.mock_hardware || opts_.sim_silent || luma::safety::NightGuard::isActive()) {
            return false;
        }
        if (global_cap_.isOpened()) {
            return true;
        }
        std::error_code ec;
        std::string dev = opts_.global_cam;
        if (!std::filesystem::exists(dev, ec) && std::filesystem::exists("/dev/video62", ec)) {
            dev = "/dev/video62";
        }
        if (!luma::safety::NightGuard::validateDeviceOpen(dev).ok()) {
            return false;
        }
        if (!std::filesystem::exists(dev, ec)) {
            return false;
        }

        // 1. Try standard V4L2 UVC MJPG (with immediate 1-frame probe per luma_pick_demo).
        if (dev != "/dev/video62" && global_cap_.open(dev, cv::CAP_V4L2)) {
            global_cap_.set(cv::CAP_PROP_BUFFERSIZE, 1.0);
            global_cap_.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
            global_cap_.set(cv::CAP_PROP_FRAME_WIDTH, 640.0);
            global_cap_.set(cv::CAP_PROP_FRAME_HEIGHT, 480.0);
            cv::Mat probe;
            if (global_cap_.read(probe) && !probe.empty()) {
                return true;
            }
            global_cap_.release();
        }

        // 2. Fallback to RK3588 MIPI CSI rkisp1 GStreamer NV12 pipeline (zero USB Hub load, ISS-006).
        const std::string gst_pipe =
            "v4l2src device=" + dev +
            " io-mode=4 ! video/x-raw,format=NV12,width=1280,height=720"
            " ! videoconvert ! video/x-raw,format=BGR ! appsink drop=true max-buffers=1 sync=false";
        if (global_cap_.open(gst_pipe, cv::CAP_GSTREAMER)) {
            std::cout << "[CAM] Opened global camera " << dev << " via GStreamer NV12 1280x720\n";
            return true;
        }
        return false;
    }

    void runGlobalCamLoop() {
        luma::core::SteadyMs next_det_ms = 0;
        luma::core::SteadyMs next_rec_ms = 0;
        while (!cam_stop_.load(std::memory_order_acquire)) {
            cv::Mat frame;
            bool ok = false;
            {
                std::lock_guard<std::mutex> cam_lock(cam_mu_);
                if (ensureGlobalCamOpenLocked()) {
                    ok = global_cap_.read(frame) && !frame.empty();
                    if (!ok && ++cam_read_failures_ >= 3U) {
                        global_cap_.release();
                        cam_read_failures_ = 0U;
                    }
                }
            }
            if (!ok) {
                std::this_thread::sleep_for(std::chrono::milliseconds(120));
                continue;
            }
            cam_read_failures_ = 0U;

            const auto now_ms = luma::core::steadyNowMs();
            if (!opts_.record_frames_dir.empty() && now_ms >= next_rec_ms) {
                next_rec_ms = now_ms + 200;
                std::vector<uint8_t> jpg;
                const std::vector<int> params{cv::IMWRITE_JPEG_QUALITY, 78};
                if (cv::imencode(".jpg", frame, jpg, params)) {
                    saveJpegFrameIfEnabled(opts_.record_frames_dir, "global", jpg.data(),
                                           jpg.size(), frame_save_seq_);
                }
            }

            if (now_ms >= next_det_ms) {
                next_det_ms = now_ms + 1200;
                std::vector<DetectedDeskItem> items;
                if (homography_.isValid()) {
                    const std::vector<luma::perception::Detection> empty_yolo;
                    const auto dets = bottle_detector_.detectGlobal(frame, homography_, empty_yolo);
                    const float inv_w = 1.0f / static_cast<float>(std::max(1, frame.cols));
                    const float inv_h = 1.0f / static_cast<float>(std::max(1, frame.rows));
                    for (const auto& d : dets) {
                        DetectedDeskItem item{};
                        item.u_norm = (d.x1 + d.x2) * 0.5f * inv_w;
                        item.v_norm = (d.y1 + 0.92f * (d.y2 - d.y1)) * inv_h;
                        item.confidence = d.confidence;
                        const float bw = d.x2 - d.x1;
                        const float bh = d.y2 - d.y1;
                        item.aspect_ratio = (bh > 1e-3f && bw > 0.0f) ? (bw / bh) : 0.0f;
                        item.label = d.label;
                        if (const auto pt =
                                homography_.mapNormalizedToDesk(item.u_norm, item.v_norm)) {
                            item.has_desk_xy = true;
                            item.x_mm = pt->x;
                            item.y_mm = pt->y;
                            item.z_mm = 0.0f;
                        }
                        items.push_back(std::move(item));
                    }
                }
                std::lock_guard<std::mutex> dlock(desk_items_mu_);
                latest_global_frame_ = frame;
                latest_desk_items_ = std::move(items);
            } else {
                std::lock_guard<std::mutex> dlock(desk_items_mu_);
                latest_global_frame_ = frame;
            }
        }
    }
#endif

    luma::core::ArmPose resolveSafeParkPoseLocked() const {
        return guard_.validatePose(park_pose_, 900U).ok() ? park_pose_ : kSafeLowTorqueParkPose;
    }

    luma::core::Status emergencyStopLocked(const char* tag) {
        (void)setLightLocked(0);
        if (sim_world_ != nullptr) {
            sim_world_->clearSpotlight();
        }
        return movePoseLocked(resolveSafeParkPoseLocked(), 900U, tag, true);
    }

    luma::core::Status setLightLocked(uint8_t pct) {
        const uint8_t clamped = std::min<uint8_t>(pct, 100U);
        if (opts_.execute && !opts_.mock_hardware && relay_) {
            const auto st = relay_->setPercent(clamped, false);
            if (!st.ok()) {
                return st;
            }
        }
        if (sim_world_ != nullptr) {
            sim_world_->setLightPercent(clamped);
        }
        state_.light_percent = clamped;
        return luma::core::Status::Ok();
    }

    luma::core::Status movePoseLocked(const luma::core::ArmPose& target,
                                      uint16_t duration_ms,
                                      const char* tag,
                                      bool enforce_low_torque_cap = true) {
        const uint16_t safe_dur = std::max<uint16_t>(duration_ms, guard_.limits().min_duration_ms);
        const auto vst = guard_.validatePose(target, safe_dur);
        if (!vst.ok()) {
            return vst;
        }
        if (enforce_low_torque_cap) {
            const float r = luma::safety::SafetyGuard::computeHorizontalRadiusMm(target.x_mm,
                                                                                 target.y_mm);
            if (r > kLowTorqueMaxRadiusMm + 0.5f) {
                return luma::core::Status::Error(
                    luma::core::ErrorCode::kSafetyViolation,
                    "Target exceeds low-torque radius cap (250mm)");
            }
        }

        if (sim_world_ != nullptr) {
            const auto now_ms = luma::core::steadyNowMs();
            const auto sst = sim_world_->commandPose(target, now_ms);
            state_ = sim_world_->armState(now_ms);
            return sst;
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

        // Mandatory 0x0B closed-loop readback check with 1x USB-hub contention retry (ISS-016)
        luma::core::ArmStateMsg rd{};
        auto rbst = driver_->verifyPoseReadback(target, rd, 1000);
        if (!rbst.ok()) {
            std::cerr << "[WARN] " << tag << " 0x0B readback retry once (" << rbst.message << ")\n";
            if (driver_->moveToPose(target, safe_dur).ok()) {
                std::this_thread::sleep_for(
                    std::chrono::milliseconds(static_cast<int>(safe_dur) + 220));
                rbst = driver_->verifyPoseReadback(target, rd, 1000);
            }
        }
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
    std::shared_ptr<luma::sim::SimDeskWorld> sim_world_;
    luma::algo::HomographyMapper homography_;
    mutable std::mutex cam_mu_;
#ifdef LUMA_ENABLE_RKNPU
    luma::perception::DeskBottleDetector bottle_detector_;
    cv::VideoCapture global_cap_;
    uint32_t cam_read_failures_ = 0U;
    std::atomic<bool> cam_stop_{false};
    std::thread cam_thread_;
    mutable std::mutex desk_items_mu_;
    cv::Mat latest_global_frame_;
    std::vector<DetectedDeskItem> latest_desk_items_;
#endif
    std::unique_ptr<luma::hal::PosixSerialTransport> arm_transport_;
    std::unique_ptr<luma::execution::NexArmDriver> driver_;
    std::unique_ptr<luma::hal::LcusRelayLight> relay_;

    mutable std::mutex hw_mu_;
    luma::core::ArmPose park_pose_;
    luma::core::ArmStateMsg state_{};
    luma::core::SteadyMs last_voltage_poll_ms_ = 0;
    bool torque_enabled_ = false;
    std::atomic<bool> torn_down_{false};
    std::atomic<uint64_t> frame_save_seq_{0};
};

// ============================================================================
// Async Hardware Action Worker (keeps 900ms 0x0B serial readbacks completely OFF
// the 20ms ALSA capture/playback audio threads to prevent XRUNs).
// ============================================================================
class AsyncActionWorker final {
public:
    AsyncActionWorker() = default;
    ~AsyncActionWorker() { stop(); }

    void start() {
        stop_flag_.store(false, std::memory_order_release);
        worker_ = std::thread([this]() { run(); });
    }

    void stop() noexcept {
        {
            std::lock_guard<std::mutex> lock(mu_);
            stop_flag_.store(true, std::memory_order_release);
            queue_.clear();
        }
        cv_.notify_all();
        if (worker_.joinable()) {
            worker_.join();
        }
    }

    void enqueue(std::function<void()> fn, bool high_priority = false) {
        if (!fn) return;
        {
            std::lock_guard<std::mutex> lock(mu_);
            if (stop_flag_.load(std::memory_order_acquire)) return;
            if (high_priority) {
                queue_.clear();
                queue_.push_front(std::move(fn));
            } else if (queue_.size() < 4U) {
                queue_.push_back(std::move(fn));
            }
        }
        cv_.notify_one();
    }

private:
    void run() {
        while (true) {
            std::function<void()> task;
            {
                std::unique_lock<std::mutex> lock(mu_);
                cv_.wait(lock, [this]() {
                    return stop_flag_.load(std::memory_order_acquire) || !queue_.empty();
                });
                if (stop_flag_.load(std::memory_order_acquire) && queue_.empty()) {
                    return;
                }
                task = std::move(queue_.front());
                queue_.pop_front();
            }
            task();
        }
    }

    std::mutex mu_;
    std::condition_variable cv_;
    std::deque<std::function<void()>> queue_;
    std::atomic<bool> stop_flag_{false};
    std::thread worker_;
};

float computeFrameRms(const int16_t* samples, std::size_t count) noexcept {
    if (samples == nullptr || count == 0U) return 0.0f;
    double sum_sq = 0.0;
    for (std::size_t i = 0; i < count; ++i) {
        const double v = static_cast<double>(samples[i]);
        sum_sq += v * v;
    }
    return static_cast<float>(std::sqrt(sum_sq / static_cast<double>(count)));
}

// ============================================================================
// Full-Duplex 20ms "LUAU" UDP Audio + Linggou R1 6-Mic ALSA/DOA + Local KWS Loop
//   - Auto-unlocks ListenGo R1 UAC beamformer on startup via setBeam(0) (ISS-022).
//   - Dual fan-out from 16kHz R1 capture:
//       1) Board-local Sherpa-ONNX KWS ("停下来" -> zero-network instant stop)
//       2) EchoGuardAecEngine / SonoraAec3 -> 20ms UDP LUAU uplink (:17448)
//   - Downlink AdaptiveJitterBuffer -> USB speaker ALSA playback + <20ms barge-in drop.
// ============================================================================
class UdpAudioBridgeLoop final {
public:
    UdpAudioBridgeLoop(const BridgeCliOptions& opts,
                       luma::core::ITransportBridge& bridge,
                       HardwareController& hw,
                       luma::app::EmbodiedToolRouter& router,
                       luma::app::V4BridgeSkillRuntime& skill_runtime)
        : opts_(opts),
          bridge_(bridge),
          hw_(hw),
          router_(router),
          skill_runtime_(skill_runtime),
          jitter_buf_(2U, 24U) {
#ifdef LUMA_HAS_SONORA_AEC3
        aec_ = std::make_unique<luma::perception::SonoraAec3Engine>();
#else
        if (opts_.aec_mode == "passthrough") {
            aec_ = std::make_unique<luma::perception::PassthroughAecEngine>();
        } else {
            aec_ = std::make_unique<luma::perception::EchoGuardAecEngine>();
        }
#endif
    }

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
        addr.sin_port = htons(opts_.udp_port);
        if (opts_.bind_address.empty() || opts_.bind_address == "0.0.0.0") {
            addr.sin_addr.s_addr = htonl(INADDR_ANY);
        } else if (::inet_pton(AF_INET, opts_.bind_address.c_str(), &addr.sin_addr) != 1) {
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

        sockaddr_in bound_addr{};
        socklen_t bound_len = sizeof(bound_addr);
        if (::getsockname(sock_fd_, reinterpret_cast<sockaddr*>(&bound_addr), &bound_len) == 0) {
            bound_udp_port_.store(ntohs(bound_addr.sin_port), std::memory_order_release);
        } else {
            bound_udp_port_.store(opts_.udp_port, std::memory_order_release);
        }

        action_worker_.start();
        initOptionalAudioHardware();

        stop_flag_.store(false, std::memory_order_release);
        rx_play_thread_ = std::thread([this]() { runRxAndPlaybackLoop(); });
        tx_cap_thread_ = std::thread([this]() { runCaptureAndTxLoop(); });
        return luma::core::Status::Ok();
    }

    void stop() noexcept {
        stop_flag_.store(true, std::memory_order_release);
        if (doa_source_) {
            doa_source_->stop();
        }
        if (rx_play_thread_.joinable()) {
            rx_play_thread_.join();
        }
        if (tx_cap_thread_.joinable()) {
            tx_cap_thread_.join();
        }
        action_worker_.stop();
#ifdef LUMA_HAS_ALSA
        {
            std::lock_guard<std::mutex> lock(playback_mu_);
            if (playback_dev_) {
                playback_dev_->close();
                playback_dev_.reset();
            }
        }
        if (capture_dev_) {
            capture_dev_->close();
            capture_dev_.reset();
        }
#endif
        if (sock_fd_ >= 0) {
            ::close(sock_fd_);
            sock_fd_ = -1;
        }
        bound_udp_port_.store(0U, std::memory_order_release);
    }

    uint16_t boundPort() const noexcept {
        return bound_udp_port_.load(std::memory_order_acquire);
    }

private:
    void publishAudioTelemetry(const std::string& json) {
        luma::core::TelemetryEnvelope env{};
        env.key_expr = "luma/v3/telemetry/audio";
        env.qos = luma::core::TransportQos::kBlockRealtime;
        env.timestamp_ms = luma::core::steadyNowMs();
        env.payload.assign(json.begin(), json.end());
        (void)bridge_.publishTelemetry(env);
    }

    bool isSpeakerRecentlyActive(luma::core::SteadyMs now_ms) const noexcept {
        const luma::core::SteadyMs last_ms = last_playback_ms_.load(std::memory_order_acquire);
        return last_ms > 0 && (now_ms - last_ms) <= 450;
    }

    void initOptionalAudioHardware() {
        const bool night_silent = opts_.sim_silent || luma::safety::NightGuard::isActive();
        if (opts_.mock_hardware || opts_.disable_audio_hw || night_silent) {
            std::cout << "[AUDIO] Physical audio devices disabled (mock=" << opts_.mock_hardware
                      << ", sim_silent=" << night_silent
                      << ", no_audio_hw=" << opts_.disable_audio_hw
                      << ", aec=" << aec_->backendName() << ")\n";
#ifdef LUMA_HAS_SHERPA_ONNX
            if (night_silent && !opts_.disable_audio_hw) {
                std::error_code ec;
                if (!opts_.kws_model_dir.empty() &&
                    std::filesystem::exists(opts_.kws_model_dir, ec)) {
                    auto kws = std::make_unique<luma::perception::SherpaKwsEngine>();
                    luma::perception::SherpaKwsConfig kcfg{};
                    kcfg.model_dir = opts_.kws_model_dir;
                    kcfg.keywords_buf =
                        "n ǐ h ǎo l ù m ǎ @你好露玛\n"
                        "g uān b ì t ái d ēng @关闭台灯\n"
                        "t íng x ià l ái @停下来\n"
                        "t íng x ia l ái @停下来\n"
                        "h uī f ù b àn d ú @恢复伴读\n";
                    kcfg.sample_rate_hz = 16000U;
                    kcfg.num_threads = 2;
                    kcfg.keywords_score = 3.5f;
                    kcfg.keywords_threshold = 0.06f;
                    if (kws->init(kcfg).ok()) {
                        std::cout << "[AUDIO] Silent-mode memory offline KWS ready ("
                                  << opts_.kws_model_dir << ")\n";
                        kws_engine_ = std::move(kws);
                    }
                }
            }
#endif
            return;
        }

        // 1. Load DOA calibration config & start Linggou R1 DOA serial (/dev/luma_doa)
        luma::algo::DoaYawConfig doa_cfg{};
        if (!opts_.doa_config_path.empty()) {
            if (luma::algo::DoaYawMapper::loadConfigFromFile(opts_.doa_config_path, doa_cfg).ok()) {
                std::cout << "[AUDIO] Loaded DOA config from " << opts_.doa_config_path
                          << " (zero_offset=" << doa_cfg.zero_offset_deg
                          << ", sign=" << doa_cfg.angle_sign << ")\n";
            }
        }
        const luma::safety::SafetyLimits hard_lim{};
        doa_cfg.min_yaw_deg = std::max(doa_cfg.min_yaw_deg, hard_lim.id1_min_deg);
        doa_cfg.max_yaw_deg = std::min(doa_cfg.max_yaw_deg, hard_lim.id1_max_deg);
        doa_mapper_ = luma::algo::DoaYawMapper(doa_cfg);

        if (!opts_.doa_serial.empty()) {
            auto doa_transport =
                std::make_shared<luma::hal::PosixSerialTransport>(opts_.doa_serial, 115200U);
            luma::perception::LinggouDoaSourceConfig src_cfg{};
            src_cfg.cooldown_ms = 900;
            doa_source_ =
                std::make_unique<luma::perception::LinggouDoaSource>(doa_transport, src_cfg);
            if (!opts_.allow_self_wake) {
                (void)doa_source_->setMuteGate(
                    [this](luma::core::SteadyMs now_ms) { return isSpeakerRecentlyActive(now_ms); });
            }
            const auto dst = doa_source_->start(
                [this](const luma::perception::linggou::WakeupEvent& ev) { onDoaWakeup(ev); });
            if (dst.ok()) {
                std::cout << "[AUDIO] Linggou R1 DOA active on " << opts_.doa_serial << "\n";
                // ISS-022: Keep R1 in 360-deg omnidirectional wake search by default (init_beam=-1)
                // so "你好露玛" wakes from any desk angle and auto-locks the speaker's directional
                // beam. Manual setBeam(0..5) locks a single beam and suppresses other angles.
                if (opts_.init_beam >= 0 && opts_.init_beam <= 5) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(150));
                    std::string beam_ack;
                    const auto bst = doa_source_->setBeam(opts_.init_beam, beam_ack, 1500);
                    if (bst.ok()) {
                        std::cout << "[AUDIO] Manual R1 startup setBeam(" << opts_.init_beam
                                  << ") (ack=" << beam_ack << ")\n";
                    } else {
                        std::cout << "[AUDIO] setBeam(" << opts_.init_beam
                                  << ") attempt: " << bst.message << "\n";
                    }
                }
            } else {
                std::cout << "[WARN] DOA serial " << opts_.doa_serial
                          << " unavailable: " << dst.message << "\n";
                doa_source_.reset();
            }
        }

#ifdef LUMA_HAS_ALSA
        // 2. Open R1 UAC 16kHz mono capture (hw:CARD=L6Microphone,DEV=0)
        if (!opts_.capture_alsa.empty()) {
            auto cap = std::make_unique<luma::hal::AlsaAudioDevice>();
            luma::hal::AudioConfig cap_cfg{};
            cap_cfg.device_name = opts_.capture_alsa;
            cap_cfg.direction = luma::hal::AudioDirection::kCapture;
            cap_cfg.sample_rate_hz = 16000U;
            cap_cfg.channels = 1U;
            cap_cfg.bits_per_sample = 16U;
            cap_cfg.period_frames = 320U;   // 20ms @ 16kHz
            cap_cfg.buffer_frames = 1600U;  // 100ms
            cap_cfg.enable_es8388_i2c_fix = false;
            const auto cst = cap->open(cap_cfg);
            if (cst.ok()) {
                std::cout << "[AUDIO] Opened R1 capture ALSA " << opts_.capture_alsa << " ("
                          << cap->config().sample_rate_hz << "Hz, " << cap->config().channels
                          << "ch)\n";
                capture_dev_ = std::move(cap);
            } else {
                std::cout << "[WARN] Capture ALSA " << opts_.capture_alsa
                          << " unavailable (" << cst.message << "); falling back to silence\n";
            }
        }

        // 3. Open USB speaker 16kHz playback (plughw:CARD=Device,DEV=0)
        if (!opts_.playback_alsa.empty()) {
            auto play = std::make_unique<luma::hal::AlsaAudioDevice>();
            luma::hal::AudioConfig play_cfg{};
            play_cfg.device_name = opts_.playback_alsa;
            play_cfg.direction = luma::hal::AudioDirection::kPlayback;
            play_cfg.sample_rate_hz = 16000U;
            play_cfg.channels = 1U;
            play_cfg.bits_per_sample = 16U;
            play_cfg.period_frames = 320U;   // 20ms @ 16kHz
            play_cfg.buffer_frames = 2560U;  // 160ms jitter cushion, instant drop() on barge-in
            play_cfg.enable_es8388_i2c_fix = false;
            const auto pst = play->open(play_cfg);
            if (pst.ok()) {
                std::cout << "[AUDIO] Opened speaker playback ALSA " << opts_.playback_alsa << " ("
                          << play->config().sample_rate_hz << "Hz, " << play->config().channels
                          << "ch)\n";
                playback_dev_ = std::move(play);
            } else {
                std::cout << "[WARN] Playback ALSA " << opts_.playback_alsa
                          << " unavailable (" << pst.message << ")\n";
            }
        }
#endif

#ifdef LUMA_HAS_SHERPA_ONNX
        // 4. Open board-local offline Sherpa-ONNX KWS ("停下来" zero-network emergency stop)
        std::error_code ec;
        if (!opts_.kws_model_dir.empty() && std::filesystem::exists(opts_.kws_model_dir, ec)) {
            auto kws = std::make_unique<luma::perception::SherpaKwsEngine>();
            luma::perception::SherpaKwsConfig kcfg{};
            kcfg.model_dir = opts_.kws_model_dir;
            // Inline multi-tone keywords buffer covers both accented ("l ái / x ià") and
            // room-air neutral-tone ("x ia") pronunciation of "停下来" for reliable offline stop.
            kcfg.keywords_buf =
                "n ǐ h ǎo l ù m ǎ @你好露玛\n"
                "g uān b ì t ái d ēng @关闭台灯\n"
                "t íng x ià l ái @停下来\n"
                "t íng x ia l ái @停下来\n"
                "h uī f ù b àn d ú @恢复伴读\n";
            kcfg.sample_rate_hz = 16000U;
            kcfg.num_threads = 2;
            kcfg.keywords_score = 3.5f;
            kcfg.keywords_threshold = 0.06f;
            const auto kst = kws->init(kcfg);
            if (kst.ok()) {
                std::cout << "[AUDIO] Offline emergency-stop KWS ready (" << opts_.kws_model_dir
                          << ")\n";
                kws_engine_ = std::move(kws);
            } else {
                std::cout << "[WARN] Offline KWS init skipped: " << kst.message << "\n";
            }
        }
#endif
    }

    void onDoaWakeup(const luma::perception::linggou::WakeupEvent& ev) {
        last_doa_wakeup_ms_.store(luma::core::steadyNowMs(), std::memory_order_release);
        if (ev.beam >= 0 && ev.beam <= 5) {
            active_beam_.store(ev.beam, std::memory_order_release);
        }
        aec_->forceDoubleTalkOpen(100U);  // Open 1.0s punch-through window on wake word
        const float cur_yaw = hw_.currentYawDeg();
        const auto plan = doa_mapper_.planTurn(ev.angle_deg, cur_yaw);

        std::ostringstream oss;
        oss << std::fixed << std::setprecision(2);
        oss << "{\"timestamp_ms\":" << luma::core::steadyNowMs()
            << ",\"event\":\"doa_wakeup\""
            << ",\"keyword\":\"" << luma::core::TcpJsonBridge::escapeJsonString(ev.keyword) << "\""
            << ",\"raw_angle_deg\":" << ev.angle_deg
            << ",\"current_yaw_deg\":" << cur_yaw
            << ",\"target_yaw_deg\":" << plan.target_yaw_deg
            << ",\"should_move\":" << (plan.should_move ? "true" : "false")
            << ",\"clamped\":" << (plan.clamped ? "true" : "false")
            << ",\"plan_status\":\"" << luma::algo::doaPlanStatusName(plan.status) << "\""
            << ",\"beam\":" << ev.beam
            << ",\"score\":" << ev.score << "}";
        publishAudioTelemetry(oss.str());

        std::cout << "[DOA] Wake kw=\"" << ev.keyword << "\" raw=" << ev.angle_deg
                  << "deg -> target_yaw=" << plan.target_yaw_deg
                  << "deg status=" << luma::algo::doaPlanStatusName(plan.status) << "\n"
                  << std::flush;

        if (plan.should_move && !skill_runtime_.isHoldingObject() &&
            skill_runtime_.activeSkillName().empty()) {
            const float target_yaw = plan.target_yaw_deg;
            action_worker_.enqueue([this, target_yaw]() {
                if (!skill_runtime_.isHoldingObject() && skill_runtime_.activeSkillName().empty()) {
                    (void)hw_.expressState("look_at_speaker", 0U, true, target_yaw);
                }
            });
        }
    }

    void triggerLocalEmergencyStop(const std::string& keyword, float score) {
        const auto now_ms = luma::core::steadyNowMs();
        const auto prev_ms = last_emergency_stop_ms_.load(std::memory_order_acquire);
        if (prev_ms > 0 && (now_ms - prev_ms) < 1200) {
            return;
        }
        last_emergency_stop_ms_.store(now_ms, std::memory_order_release);

        const std::size_t flushed = jitter_buf_.flush();
        aec_->requestReset();
#ifdef LUMA_HAS_ALSA
        {
            std::lock_guard<std::mutex> lock(playback_mu_);
            if (playback_dev_ && playback_dev_->isOpen()) {
                (void)playback_dev_->drop();
            }
        }
#endif
        router_.cancelSpotlightLease();

        std::ostringstream oss;
        oss << std::fixed << std::setprecision(2);
        oss << "{\"timestamp_ms\":" << now_ms
            << ",\"event\":\"local_emergency_stop\""
            << ",\"keyword\":\"" << luma::core::TcpJsonBridge::escapeJsonString(keyword) << "\""
            << ",\"score\":" << score
            << ",\"flushed_frames\":" << flushed << "}";
        publishAudioTelemetry(oss.str());

        std::cout << "[LOCAL-KWS-STOP] Emergency stop triggered by \"" << keyword
                  << "\" (score=" << score << ")\n"
                  << std::flush;

        action_worker_.enqueue(
            [this]() { (void)skill_runtime_.emergencyStop("local_kws_emergency_stop"); },
            /*high_priority=*/true);
    }

    void runRxAndPlaybackLoop() {
        uint8_t rx_buf[2048];
        std::vector<int16_t> playback_frame;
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
                    {
                        std::lock_guard<std::mutex> lock(peer_mu_);
                        last_peer_ = peer;
                        has_peer_ = true;
                    }
                    const uint64_t rx_cnt =
                        packets_received_.fetch_add(1U, std::memory_order_relaxed) + 1U;

                    if ((hdr.flags & luma::core::kUdpAudioFlagBargeInFlush) != 0U) {
                        const auto t0 = std::chrono::steady_clock::now();
                        const std::size_t flushed = jitter_buf_.flush();
                        aec_->requestReset();
#ifdef LUMA_HAS_ALSA
                        {
                            std::lock_guard<std::mutex> lock(playback_mu_);
                            if (playback_dev_ && playback_dev_->isOpen()) {
                                (void)playback_dev_->drop();
                            }
                        }
#endif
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
                            << ",\"packets_received\":" << rx_cnt
                            << ",\"aec_backend\":\"" << aec_->backendName() << "\"}";
                        publishAudioTelemetry(oss.str());
                        continue;
                    }

                    // Empty keepalive/peer-registration packet (payload_bytes == 0): do not push to JB.
                    if (hdr.payload_bytes == 0U ||
                        static_cast<std::size_t>(n) <= luma::core::kUdpAudioHeaderBytes) {
                        continue;
                    }

                    const std::size_t avail_bytes =
                        static_cast<std::size_t>(n) - luma::core::kUdpAudioHeaderBytes;
                    const std::size_t copy_bytes =
                        std::min<std::size_t>(avail_bytes, hdr.payload_bytes);
                    const uint8_t* pay = rx_buf + luma::core::kUdpAudioHeaderBytes;

                    // F06: Silent 0 dB near-end PCM memory injection -> bypass speaker playback
                    // and drive board-local SherpaKwsEngine + EchoGuardAecEngine directly!
                    if ((hdr.flags & luma::core::kUdpAudioFlagSimNearEndInject) != 0U) {
                        (void)sim_near_injector_.ingestPayloadBytes(pay, copy_bytes);
                        continue;
                    }

                    const std::size_t sample_count = copy_bytes / 2U;
                    std::vector<int16_t> pcm(luma::perception::kAecFrameSamples20ms, 0);
                    const std::size_t to_decode =
                        std::min<std::size_t>(sample_count, pcm.size());
                    for (std::size_t i = 0; i < to_decode; ++i) {
                        pcm[i] = static_cast<int16_t>(luma::core::readLe16(pay + i * 2U));
                    }
                    jitter_buf_.push(hdr.seq, std::move(pcm));
                }
            }

            const auto now = std::chrono::steady_clock::now();
            if (now >= next_tick) {
                next_tick += std::chrono::milliseconds(20);
                if (now > next_tick + std::chrono::milliseconds(60)) {
                    next_tick = now + std::chrono::milliseconds(20);
                }
                if (jitter_buf_.popNext(playback_frame, luma::perception::kAecFrameSamples20ms)) {
                    if (computeFrameRms(playback_frame.data(), playback_frame.size()) > 1.0f) {
                        last_playback_ms_.store(luma::core::steadyNowMs(),
                                                std::memory_order_release);
                    }
                    aec_->pushFarEndReference(playback_frame.data(), playback_frame.size());
#ifdef LUMA_HAS_ALSA
                    {
                        std::lock_guard<std::mutex> lock(playback_mu_);
                        if (playback_dev_ && playback_dev_->isOpen()) {
                            std::size_t written = 0;
                            (void)playback_dev_->writeFrames(playback_frame.data(),
                                                             playback_frame.size(), 60U, written);
                        }
                    }
#endif
                }
            }
        }
    }

    void runCaptureAndTxLoop() {
        std::vector<int16_t> near_frame(luma::perception::kAecFrameSamples20ms, 0);
        std::vector<int16_t> clean_frame(luma::perception::kAecFrameSamples20ms, 0);
#ifdef LUMA_HAS_SHERPA_ONNX
        std::vector<float> kws_float_buf(luma::perception::kAecFrameSamples20ms, 0.0f);
#endif
        uint32_t tx_seq = 1U;
        auto next_synth_tick = std::chrono::steady_clock::now() + std::chrono::milliseconds(20);
        auto next_tx_floor = std::chrono::steady_clock::now();
        luma::core::SteadyMs next_stats_ms = luma::core::steadyNowMs() + 2000;
#ifdef LUMA_HAS_ALSA
        uint32_t consecutive_cap_failures = 0U;
#endif
        float max_near_rms_window = 0.0f;
        float max_clean_rms_window = 0.0f;

        while (!stop_flag_.load(std::memory_order_acquire)) {
            bool captured_hw = false;
#ifdef LUMA_HAS_ALSA
            if (capture_dev_ && capture_dev_->isOpen()) {
                std::size_t total_got = 0;
                int retry_reads = 0;
                while (total_got < near_frame.size() &&
                       !stop_flag_.load(std::memory_order_acquire) && retry_reads < 16) {
                    std::size_t got = 0;
                    const auto rst = capture_dev_->readFrames(
                        near_frame.data() + total_got, near_frame.size() - total_got, 250U, got);
                    if (rst.ok()) {
                        if (got > 0U) {
                            total_got += got;
                        } else {
                            ++retry_reads;
                            std::this_thread::sleep_for(std::chrono::milliseconds(2));
                        }
                        continue;
                    }
                    if (rst.code == luma::core::ErrorCode::kTimeout) {
                        // ALSA period size (~213 frames on USB UAC) returned partial chunk then -EAGAIN;
                        // wait briefly for remaining samples instead of zero-padding mid-frame!
                        ++retry_reads;
                        std::this_thread::sleep_for(std::chrono::milliseconds(2));
                        continue;
                    }
                    break;
                }
                if (total_got == near_frame.size()) {
                    captured_hw = true;
                    consecutive_cap_failures = 0U;
                } else if (total_got > 0U) {
                    std::fill(near_frame.begin() + static_cast<std::ptrdiff_t>(total_got),
                              near_frame.end(), 0);
                    captured_hw = true;
                    consecutive_cap_failures = 0U;
                } else {
                    ++consecutive_cap_failures;
                    if (consecutive_cap_failures >= 8U) {
                        // Self-heal UAC capture handle after transient USB Hub stall.
                        const auto cfg = capture_dev_->config();
                        capture_dev_->close();
                        (void)capture_dev_->open(cfg);
                        consecutive_cap_failures = 0U;
                    }
                }
            }
#endif
            bool captured_sim = false;
            (void)captured_sim;
            if (!captured_hw) {
                if (sim_near_injector_.popFrame20ms(near_frame)) {
                    captured_sim = true;
                    // Pace multi-frame burst injections smoothly without dropping any frame
                    std::this_thread::sleep_for(std::chrono::milliseconds(5));
                    next_synth_tick = std::chrono::steady_clock::now() + std::chrono::milliseconds(20);
                } else {
                    std::this_thread::sleep_until(next_synth_tick);
                    next_synth_tick += std::chrono::milliseconds(20);
                    std::fill(near_frame.begin(), near_frame.end(), 0);
                }
            }

            const float near_rms = computeFrameRms(near_frame.data(), near_frame.size());
            const auto now_tp = std::chrono::steady_clock::now();
            if (captured_hw && near_rms < 1.0f && now_tp < next_tx_floor) {
                // Drain R1 pre-wake standby dummy zero-packets (>50Hz) without flooding UDP uplink.
                continue;
            }
            next_tx_floor = now_tp + std::chrono::milliseconds(18);
            if (near_rms > max_near_rms_window) {
                max_near_rms_window = near_rms;
            }

#ifdef LUMA_HAS_SHERPA_ONNX
            // Fan-out #1: Board-local offline emergency stop ("停下来") — works even with Ethernet unplugged!
            // When captured_sim is true (0 dB memory injection), zero physical speaker bleed exists so KWS stays live.
            if (kws_engine_ && kws_engine_->isReady() &&
                (captured_sim || !isSpeakerRecentlyActive(luma::core::steadyNowMs()))) {
                int32_t frame_peak = 0;
                for (std::size_t i = 0; i < near_frame.size(); ++i) {
                    const int32_t a = std::abs(static_cast<int32_t>(near_frame[i]));
                    if (a > frame_peak) frame_peak = a;
                }
                // Adaptive non-clipping gain: boost quiet far-field speech while never clipping loud speech.
                float eff_gain = opts_.kws_gain;
                if (frame_peak > 800 && frame_peak < 9000) {
                    eff_gain = std::min(2.4f, 14000.0f / static_cast<float>(frame_peak));
                } else if (frame_peak >= 14000) {
                    eff_gain = std::min(eff_gain, 24000.0f / static_cast<float>(frame_peak));
                }
                for (std::size_t i = 0; i < near_frame.size(); ++i) {
                    const float scaled =
                        (static_cast<float>(near_frame[i]) / 32768.0f) * eff_gain;
                    kws_float_buf[i] = std::clamp(scaled, -1.0f, 1.0f);
                }
                std::string hit_kw;
                float hit_score = 0.0f;
                if (kws_engine_->feedAudio(kws_float_buf.data(), kws_float_buf.size(), hit_kw,
                                           hit_score)) {
                    if (hit_kw.find("停下来") != std::string::npos ||
                        hit_kw.find("关闭台灯") != std::string::npos) {
                        triggerLocalEmergencyStop(hit_kw, hit_score);
                    } else if (hit_kw.find("你好露玛") != std::string::npos) {
                        // ISS-018 dual-redundant wake fallback: if R1 UART 0x04 temporarily stays
                        // silent while UAC is streaming, Sherpa-ONNX KWS opens the stage-ptt gate.
                        const auto now_wake = luma::core::steadyNowMs();
                        const auto prev_wake =
                            last_doa_wakeup_ms_.load(std::memory_order_acquire);
                        if (prev_wake == 0 || (now_wake - prev_wake) > 1500) {
                            last_doa_wakeup_ms_.store(now_wake, std::memory_order_release);
                            aec_->forceDoubleTalkOpen(100U);
                            const float cur_yaw = hw_.currentYawDeg();
                            std::ostringstream woss;
                            woss << std::fixed << std::setprecision(2);
                            woss << "{\"timestamp_ms\":" << now_wake
                                 << ",\"event\":\"doa_wakeup\""
                                 << ",\"keyword\":\"你好露玛\""
                                 << ",\"source\":\"sherpa_kws_fallback\""
                                 << ",\"raw_angle_deg\":-1"
                                 << ",\"current_yaw_deg\":" << cur_yaw
                                 << ",\"target_yaw_deg\":" << cur_yaw
                                 << ",\"should_move\":false"
                                 << ",\"clamped\":false"
                                 << ",\"plan_status\":\"kKwsFallback\""
                                 << ",\"beam\":" << active_beam_.load(std::memory_order_acquire)
                                 << ",\"score\":" << hit_score << "}";
                            publishAudioTelemetry(woss.str());
                            std::cout << "[DOA-KWS-FALLBACK] Wake kw=\"" << hit_kw
                                      << "\" (score=" << hit_score << ")\n"
                                      << std::flush;
                        }
                    }
                }
            }
#endif

            // Fan-out #2: AEC / EchoGuard -> 20ms UDP LUAU uplink to Host (:17448)
            (void)aec_->process20ms(near_frame.data(), clean_frame.data(), clean_frame.size());
            const float clean_rms = computeFrameRms(clean_frame.data(), clean_frame.size());
            if (clean_rms > max_clean_rms_window) {
                max_clean_rms_window = clean_rms;
            }

            sockaddr_in peer_copy{};
            bool have_peer = false;
            {
                std::lock_guard<std::mutex> lock(peer_mu_);
                peer_copy = last_peer_;
                have_peer = has_peer_;
            }

            if (have_peer) {
                constexpr std::size_t kPcmBytes =
                    luma::perception::kAecFrameSamples20ms * 2U;
                uint8_t tx_buf[luma::core::kUdpAudioHeaderBytes + kPcmBytes];
                luma::core::UdpAudioFrameHeader tx_hdr{};
                tx_hdr.flags = (clean_rms < 12.0f) ? luma::core::kUdpAudioFlagSilence : 0U;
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
                    const ssize_t sent =
                        ::sendto(sock_fd_, tx_buf, sizeof(tx_buf), MSG_NOSIGNAL,
                                 reinterpret_cast<const sockaddr*>(&peer_copy), sizeof(peer_copy));
                    if (sent > 0) {
                        packets_sent_.fetch_add(1U, std::memory_order_relaxed);
                    }
                }
            }

            const auto now_ms = luma::core::steadyNowMs();
            if (now_ms >= next_stats_ms) {
                next_stats_ms = now_ms + 2000;
                const auto jb_stats = jitter_buf_.stats();
                std::ostringstream oss;
                oss << std::fixed << std::setprecision(2);
                oss << "{\"timestamp_ms\":" << now_ms
                    << ",\"event\":\"audio_stats\""
                    << ",\"max_near_rms\":" << max_near_rms_window
                    << ",\"max_clean_rms\":" << max_clean_rms_window
                    << ",\"packets_sent\":" << packets_sent_.load(std::memory_order_relaxed)
                    << ",\"packets_received\":" << packets_received_.load(std::memory_order_relaxed)
                    << ",\"sim_injected_frames\":" << sim_near_injector_.stats().frames_popped
                    << ",\"jitter_p50_ms\":" << jb_stats.jitter_p50_ms
                    << ",\"jitter_p99_ms\":" << jb_stats.jitter_p99_ms
                    << ",\"plc_frames\":" << jb_stats.plc_frames
                    << ",\"loss_rate\":" << std::setprecision(4) << jb_stats.loss_rate
                    << std::setprecision(2)
                    << ",\"reordered_packets\":" << jb_stats.reordered_packets
                    << ",\"late_dropped\":" << jb_stats.late_dropped
                    << ",\"effective_prefetch_frames\":" << jb_stats.effective_prefetch_frames
                    << ",\"capture_hw\":" << (captured_hw ? "true" : "false")
                    << ",\"aec_backend\":\"" << aec_->backendName() << "\"}";
                publishAudioTelemetry(oss.str());
                max_near_rms_window = 0.0f;
                max_clean_rms_window = 0.0f;
            }
        }
    }

    BridgeCliOptions opts_;
    luma::core::ITransportBridge& bridge_;
    HardwareController& hw_;
    luma::app::EmbodiedToolRouter& router_;
    luma::app::V4BridgeSkillRuntime& skill_runtime_;
    int sock_fd_ = -1;
    std::atomic<bool> stop_flag_{false};
    std::thread rx_play_thread_;
    std::thread tx_cap_thread_;

    std::mutex peer_mu_;
    sockaddr_in last_peer_{};
    bool has_peer_ = false;

    std::unique_ptr<luma::perception::IAecEngine> aec_;
    luma::perception::AdaptiveJitterBuffer jitter_buf_;
    luma::perception::SimNearEndAudioInjector sim_near_injector_;
    luma::algo::DoaYawMapper doa_mapper_;
    std::unique_ptr<luma::perception::LinggouDoaSource> doa_source_;
    AsyncActionWorker action_worker_;
    std::atomic<uint16_t> bound_udp_port_{0};

#ifdef LUMA_HAS_ALSA
    std::unique_ptr<luma::hal::AlsaAudioDevice> capture_dev_;
    std::mutex playback_mu_;
    std::unique_ptr<luma::hal::AlsaAudioDevice> playback_dev_;
#endif
#ifdef LUMA_HAS_SHERPA_ONNX
    std::unique_ptr<luma::perception::SherpaKwsEngine> kws_engine_;
#endif

    std::atomic<luma::core::SteadyMs> last_playback_ms_{0};
    std::atomic<luma::core::SteadyMs> last_doa_wakeup_ms_{0};
    std::atomic<luma::core::SteadyMs> last_emergency_stop_ms_{0};
    std::atomic<int> active_beam_{0};
    std::atomic<uint64_t> packets_received_{0};
    std::atomic<uint64_t> packets_sent_{0};
};

}  // namespace

int main(int argc, char** argv) {
    bool silent_night = false;
    if (const int ng_rc = luma::safety::NightGuard::enforceCliEntry(argc, argv, &silent_night);
        ng_rc != 0) {
        return ng_rc;
    }

    BridgeCliOptions opts{};
    if (!parseArgs(argc, argv, opts)) {
        printUsage(argv[0]);
        return 2;
    }

    if (silent_night || opts.sim_silent || luma::safety::NightGuard::isActive()) {
        if (opts.execute) {
            std::cerr << "[NIGHT-GUARD] Refusing luma_v4_bridge --execute in silent-night mode.\n";
            return luma::safety::NightGuard::kRefusalExitCode;
        }
        opts.sim_silent = true;
        opts.mock_hardware = true;
        luma::safety::NightGuard::setSimSilentActive(true);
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

    std::shared_ptr<luma::sim::SimDeskWorld> sim_world;
    if (opts.mock_hardware || opts.sim_silent || luma::safety::NightGuard::isActive()) {
        luma::sim::SimDeskWorldConfig sim_cfg{};
        sim_cfg.record_frames_dir = opts.record_frames_dir;
        sim_world = std::make_shared<luma::sim::SimDeskWorld>(sim_cfg);
    }

    HardwareController hw(opts, guard, sim_world);
    if (const auto hst = hw.init(); !hst.ok()) {
        std::cerr << "[FATAL] HardwareController init failed: " << hst.message << "\n";
        return 1;
    }

    luma::app::V4BridgeSkillRuntimeConfig rt_cfg{};
    if (sim_world != nullptr) {
        luma::app::V4BridgeSkillRuntimeConfig::populateForSimWorld(*sim_world, rt_cfg);
    } else {
        rt_cfg.homography = hw.homography();
        rt_cfg.pick_place_cfg.target_labels = {
            "bottle_orange", "bottle_blue", "bottle", "cup", "mouse", "remote",
        };
        rt_cfg.pick_place_cfg.enable_claw_closed_loop = true;
        rt_cfg.pick_place_cfg.enable_place_verification = true;
    }

    luma::app::V4BridgeActuatorCallbacks act_cbs{};
    if (sim_world == nullptr) {
        act_cbs.execute_skill_cmd = [&hw](const luma::core::SkillCmdMsg& cmd,
                                          luma::core::SteadyMs now_ms,
                                          luma::core::ArmPose& out_pose) {
            return hw.executeSkillCmd(cmd, now_ms, out_pose);
        };
        act_cbs.query_arm_pose = [&hw](luma::core::SteadyMs) {
            return hw.pollArmState().gripper_pose;
        };
        act_cbs.query_desk_objects = [&hw](luma::core::SteadyMs now_ms, uint32_t seq) {
            std::optional<luma::core::DeskObjectsMsg> res;
            res.emplace(hw.buildDeskObjectsMsg(now_ms, seq));
            return res;
        };
        act_cbs.on_holding_estop = [&hw](const luma::core::ArmPose& hold_pose,
                                         luma::core::SteadyMs now_ms) {
            return hw.emergencyStopHolding(hold_pose, now_ms);
        };
        act_cbs.on_idle_park = [&hw](luma::core::SteadyMs) {
            return hw.emergencyStopIdle("idle_estop_park");
        };
    }

    luma::app::V4BridgeSkillRuntime skill_runtime(guard, std::move(rt_cfg), sim_world,
                                                  std::move(act_cbs));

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
    skill_runtime.bindTransportBridge(*bridge);

    luma::app::EmbodiedToolCallbacks callbacks{};
    callbacks.is_holding_object = [&skill_runtime]() { return skill_runtime.isHoldingObject(); };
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
    callbacks.on_spotlight_release = [&hw, &skill_runtime]() {
        hw.spotlightRelease(skill_runtime.isHoldingObject());
    };
    callbacks.on_run_skill = [&skill_runtime](const std::string& skill) {
        return skill_runtime.runSkill(skill);
    };

    luma::app::EmbodiedToolRouter router(*bridge, guard, std::move(callbacks));
    if (const auto rst = router.registerAll(); !rst.ok()) {
        std::cerr << "[FATAL] EmbodiedToolRouter registerAll failed: " << rst.message << "\n";
        bridge->close();
        return 1;
    }

    UdpAudioBridgeLoop udp_loop(opts, *bridge, hw, router, skill_runtime);
    if (const auto ust = udp_loop.start(); !ust.ok()) {
        std::cerr << "[FATAL] UDP audio bridge start failed: " << ust.message << "\n";
        bridge->close();
        return 1;
    }

    const uint16_t actual_tcp_port =
        (tcp_bridge_raw != nullptr) ? tcp_bridge_raw->boundPort() : opts.port;
    const uint16_t actual_udp_port = udp_loop.boundPort();
    luma::core::BoardDiscoveryInfo disc_info{};
    disc_info.board_id = "luma-rk3588";
    disc_info.tcp_port = actual_tcp_port;
    disc_info.udp_audio_port = actual_udp_port;
    disc_info.discovery_port = opts.discovery_port;
    disc_info.sim_silent = opts.sim_silent || luma::safety::NightGuard::isActive();
    disc_info.dry_run = !opts.execute;
    disc_info.version = "v4";

    std::unique_ptr<luma::core::BoardDiscoveryResponder> discovery_responder;
    if (opts.discovery_port > 0U || opts.discovery_port_explicit) {
        auto resp = std::make_unique<luma::core::BoardDiscoveryResponder>(
            opts.bind_address, opts.discovery_port, disc_info);
        const auto dst = resp->start();
        if (dst.ok()) {
            discovery_responder = std::move(resp);
        } else if (opts.discovery_port_explicit) {
            std::cerr << "[FATAL] Board discovery responder start failed: " << dst.message << "\n";
            udp_loop.stop();
            bridge->close();
            return 1;
        } else {
            std::cout << "[WARN] Discovery UDP responder skipped (" << dst.message << ")\n";
        }
    }

    const uint16_t actual_disc_port =
        discovery_responder ? discovery_responder->boundPort() : uint16_t{0};
    if (tcp_bridge_raw != nullptr) {
        std::cout << "[READY] TcpJsonBridge listening on " << opts.bind_address << ":"
                  << actual_tcp_port << ", UDP audio on :" << actual_udp_port
                  << ", discovery on :" << actual_disc_port << "\n"
                  << std::flush;
    } else {
        std::cout << "[READY] ZenohTransportBridge open, UDP audio on :" << actual_udp_port
                  << ", discovery on :" << actual_disc_port << "\n"
                  << std::flush;
    }

    std::atomic<bool> skill_stop{false};
    std::thread skill_thread([&skill_runtime, &skill_stop]() {
        while (!skill_stop.load(std::memory_order_acquire)) {
            const auto ts = luma::core::steadyNowMs();
            (void)skill_runtime.step(ts);
            std::this_thread::sleep_for(std::chrono::milliseconds(30));
        }
    });

    const luma::core::SteadyMs start_ms = luma::core::steadyNowMs();
    luma::core::SteadyMs next_arm_pub_ms = start_ms;
    luma::core::SteadyMs next_vision_pub_ms = start_ms;
    luma::core::SteadyMs next_sim_rec_ms = start_ms;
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

        // 5 FPS uniform 1280x720 SimDeskWorld HUD frame recording for mpph264enc archive
        if (sim_world != nullptr && !opts.record_frames_dir.empty() && now_ms >= next_sim_rec_ms) {
            next_sim_rec_ms = now_ms + 200;
            (void)sim_world->renderGlobalJpeg(now_ms, /*record_if_enabled=*/true);
        }

        // Periodic arm_state telemetry (enriched with live SkillRegistry state & holding lock)
        if (now_ms >= next_arm_pub_ms) {
            next_arm_pub_ms = now_ms + opts.telemetry_period_ms;
            const auto arm_state = hw.pollArmState();
            const auto skill_snap = skill_runtime.snapshot();
            const std::string json =
                serializeArmStateJson(arm_state, !opts.execute, bridge->activeEpoch(), &skill_snap);
            luma::core::TelemetryEnvelope env{};
            env.key_expr = "luma/v3/telemetry/arm_state";
            env.qos = luma::core::TransportQos::kDropTelemetry;
            env.timestamp_ms = now_ms;
            env.payload.assign(json.begin(), json.end());
            (void)bridge->publishTelemetry(env);
        }

        // Periodic desk_objects telemetry (SimDeskWorld HSV or cam_thread_ cache)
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

    skill_stop.store(true, std::memory_order_release);
    if (skill_thread.joinable()) {
        skill_thread.join();
    }
    if (discovery_responder) {
        discovery_responder->stop();
    }
    udp_loop.stop();
    bridge->close();
    hw.safeTeardown(skill_runtime.isHoldingObject());
    std::cout << "[SHUTDOWN] luma_v4_bridge stopped cleanly\n";
    return 0;
}
