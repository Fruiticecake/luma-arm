#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "luma/algo/doa_yaw_mapper.hpp"
#include "luma/core/types.hpp"
#include "luma/execution/nexarm_driver.hpp"
#include "luma/execution/tts_engine.hpp"
#include "luma/hal/audio_device.hpp"
#include "luma/hal/posix_serial_transport.hpp"
#include "luma/perception/linggou_doa_protocol.hpp"
#include "luma/perception/linggou_doa_source.hpp"
#include "luma/safety/safety_guard.hpp"

#ifdef LUMA_HAS_SHERPA_ONNX
#include "luma/execution/sherpa_tts_engine.hpp"
#endif

namespace {

volatile std::sig_atomic_t g_stop = 0;

void onSignal(int) {
    g_stop = 1;
}

void printUsage(const char* prog) {
    std::cerr
        << "Usage: " << prog << " [options]\n"
        << "Modes:\n"
        << "  --mode <listen|track|self-test|set-keyword> (default: track)\n"
        << "Safety (default is ZERO-MOTION --dry-run):\n"
        << "  --dry-run                  Print mapped yaw/pulse & SafetyGuard verdict only (default)\n"
        << "  --execute                  Actually move NexArm base servo ID1 (with 0x0B readback)\n"
        << "  --return-origin            Return ID1 to initial pulse before exit\n"
        << "  --hold-ms <ms>             Hold duration after move before return/next (default: 1200)\n"
        << "  --no-arm                   Skip opening NexArm serial (listen/self-test acoustic only)\n"
        << "Devices:\n"
        << "  --doa-serial <dev>         DOA serial path (default: /dev/luma_doa)\n"
        << "  --doa-baud <baud>          DOA serial baud (default: 115200)\n"
        << "  --arm-serial <dev>         NexArm serial path (default: /dev/luma_nexarm)\n"
        << "  --arm-baud <baud>          NexArm serial baud (default: 1000000)\n"
        << "DOA Mapping & Safety Limits:\n"
        << "  --doa-zero-offset <deg>    Raw DOA angle facing arm +X front (default: 0.0)\n"
        << "  --doa-sign <+1|-1>         Angle sign mapping R1->ID1 (default: -1.0)\n"
        << "  --mount-mode <fixed|rotating> Array mount mode (default: fixed)\n"
        << "  --yaw-min <deg>            Soft min yaw inside SafetyGuard (default: -115.0)\n"
        << "  --yaw-max <deg>            Soft max yaw inside SafetyGuard (default: 28.0)\n"
        << "  --deadband-deg <deg>       Ignore yaw delta below deadband (default: 5.0)\n"
        << "  --max-step-deg <deg>       Optional per-turn step cap, 0=off (default: 0.0)\n"
        << "  --out-of-range <clamp|reject> Policy outside [yaw-min, yaw-max] (default: clamp)\n"
        << "  --reject-rear-margin <deg> Reject rear blind zone past limit+margin (default: 35.0)\n"
        << "  --max-speed-dps <deg/s>    Max base turn speed (default: 45.0)\n"
        << "  --min-duration-ms <ms>     Min smooth turn duration >=200 (default: 600)\n"
        << "  --min-score <float>        Min wakeup score filter, 0=off (default: 0.0)\n"
        << "  --cooldown-ms <ms>         Wakeup event cooldown (default: 800)\n"
        << "Wake Word & Self-Test TTS:\n"
        << "  --wake-phrase <utf8>       Wake word for set-keyword/self-test (default: 你好露玛)\n"
        << "  --keyword-threshold <500..1500> Threshold for set-keyword (default: 700)\n"
        << "  --query-version            Query R1 firmware version on startup\n"
        << "  --duration-sec <sec>       Run duration for listen/track, <=0 forever (default: 30)\n"
        << "  --rounds <N>               Self-test rounds (default: 3)\n"
        << "  --wait-doa-ms <ms>         Wait timeout per round for DOA frame (default: 5000)\n"
        << "  --round-interval-ms <ms>   Pause between self-test rounds (default: 2500)\n"
        << "  --tts-model-dir <dir>      Offline sherpa-onnx TTS dir for self-test\n"
        << "  --tts-device <alsa>        USB speaker ALSA device (default: plughw:CARD=Device,DEV=0)\n"
        << "  --tts-gain <float>         TTS software gain (default: 1.0)\n"
        << "  --tts-speed <float>        TTS speech speed (default: 1.0)\n"
        << "  --tts-threads <N>          TTS inference threads (default: 4)\n";
}

luma::core::Status readArmStateWithRetry(luma::execution::NexArmDriver& driver,
                                         luma::core::ArmStateMsg& out,
                                         int max_attempts = 6,
                                         int retry_delay_ms = 300) {
    luma::core::Status last_st =
        luma::core::Status::Error(luma::core::ErrorCode::kTimeout, "No attempts run");
    for (int attempt = 1; attempt <= max_attempts && g_stop == 0; ++attempt) {
        last_st = driver.getCurrentState(out, 1000);
        if (last_st.ok()) {
            return last_st;
        }
        if (attempt < max_attempts) {
            std::this_thread::sleep_for(std::chrono::milliseconds(retry_delay_ms));
        }
    }
    return last_st;
}

void printArmState(const char* tag, const luma::core::ArmStateMsg& st) {
    const float yaw_xy =
        luma::safety::SafetyGuard::computeBaseYawDeg(st.gripper_pose.x_mm, st.gripper_pose.y_mm);
    const float yaw_id1 = luma::algo::DoaYawMapper::pulseToYawDeg(st.servo_pulses[0]);
    const float reach = luma::safety::SafetyGuard::computeHorizontalRadiusMm(st.gripper_pose.x_mm,
                                                                             st.gripper_pose.y_mm);
    std::cout << tag << " Pose: X=" << std::fixed << std::setprecision(1) << st.gripper_pose.x_mm
              << " Y=" << st.gripper_pose.y_mm << " Z=" << st.gripper_pose.z_mm
              << " R=" << reach << "mm Pitch=" << st.gripper_pose.pitch_deg
              << " ID1=" << st.servo_pulses[0] << " (yaw_id1=" << yaw_id1
              << " deg, yaw_xy=" << yaw_xy << " deg)\n";
}

bool executeSafeId1Turn(luma::execution::NexArmDriver& driver,
                        int16_t target_pulse,
                        uint16_t duration_ms,
                        int16_t& out_actual_pulse,
                        int16_t& out_pulse_err) {
    constexpr int16_t kMaxAcceptablePulseErr = 35;  // ~3.1 deg
    for (int attempt = 1; attempt <= 2; ++attempt) {
        const auto mv_st = driver.moveSingleServo(1, target_pulse, duration_ms);
        if (!mv_st.ok()) {
            std::cerr << "[EXEC-FAIL] moveSingleServo(ID1=" << target_pulse
                      << ", dur=" << duration_ms << "ms): "
                      << luma::core::errorCodeName(mv_st.code) << " (" << mv_st.message << ")\n";
            return false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(duration_ms + 250U));

        luma::core::ArmStateMsg rd{};
        const auto rd_st = readArmStateWithRetry(driver, rd, 3, 150);
        if (!rd_st.ok()) {
            std::cerr << "[WARN] 0x0B readback failed after ID1 move: " << rd_st.message << "\n";
            out_actual_pulse = target_pulse;
            out_pulse_err = 0;
            return true;
        }
        out_actual_pulse = rd.servo_pulses[0];
        out_pulse_err = static_cast<int16_t>(std::abs(out_actual_pulse - target_pulse));
        if (out_pulse_err <= kMaxAcceptablePulseErr) {
            return true;
        }
        std::cerr << "[WARN] ID1 readback mismatch attempt=" << attempt
                  << " target=" << target_pulse << " actual=" << out_actual_pulse
                  << " err=" << out_pulse_err << " pulses"
                  << (attempt == 1 ? " -> retrying once (ISS-016 guard)\n" : " -> giving up\n");
    }
    return false;
}

}  // namespace

int main(int argc, char** argv) {
    std::string mode = "track";
    bool execute = false;
    bool return_origin = false;
    bool no_arm = false;
    bool query_version = false;

    std::string doa_serial = "/dev/luma_doa";
    uint32_t doa_baud = 115200U;
    std::string arm_serial = "/dev/luma_nexarm";
    uint32_t arm_baud = 1000000U;

    luma::algo::DoaYawConfig map_cfg{};
    float min_score = 0.0f;
    int64_t cooldown_ms = 800;

    std::string wake_phrase = "你好露玛";
    int keyword_threshold = 700;
    int duration_sec = 30;
    int hold_ms = 1200;
    int rounds = 3;
    int wait_doa_ms = 5000;
    int round_interval_ms = 2500;

    std::string tts_model_dir;
    std::string tts_device = "plughw:CARD=Device,DEV=0";
    float tts_gain = 1.0f;
    float tts_speed = 1.0f;
    int32_t tts_threads = 4;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto needVal = [&](const char* flag) -> std::string {
            if (i + 1 >= argc) {
                std::cerr << "Missing value for " << flag << "\n";
                std::exit(2);
            }
            return argv[++i];
        };

        if (arg == "--mode") mode = needVal("--mode");
        else if (arg == "--dry-run") execute = false;
        else if (arg == "--execute") execute = true;
        else if (arg == "--return-origin") return_origin = true;
        else if (arg == "--hold-ms") hold_ms = std::stoi(needVal("--hold-ms"));
        else if (arg == "--no-arm") no_arm = true;
        else if (arg == "--query-version") query_version = true;
        else if (arg == "--doa-serial") doa_serial = needVal("--doa-serial");
        else if (arg == "--doa-baud") doa_baud = static_cast<uint32_t>(std::stoul(needVal("--doa-baud")));
        else if (arg == "--arm-serial") arm_serial = needVal("--arm-serial");
        else if (arg == "--arm-baud") arm_baud = static_cast<uint32_t>(std::stoul(needVal("--arm-baud")));
        else if (arg == "--doa-zero-offset") map_cfg.zero_offset_deg = std::stof(needVal("--doa-zero-offset"));
        else if (arg == "--doa-sign") map_cfg.angle_sign = std::stof(needVal("--doa-sign"));
        else if (arg == "--mount-mode") {
            const std::string m = needVal("--mount-mode");
            if (m == "fixed") map_cfg.mount_mode = luma::algo::DoaMountMode::kFixedBase;
            else if (m == "rotating") map_cfg.mount_mode = luma::algo::DoaMountMode::kRotatingArm;
            else {
                std::cerr << "Invalid --mount-mode: " << m << "\n";
                return 2;
            }
        } else if (arg == "--yaw-min") map_cfg.min_yaw_deg = std::stof(needVal("--yaw-min"));
        else if (arg == "--yaw-max") map_cfg.max_yaw_deg = std::stof(needVal("--yaw-max"));
        else if (arg == "--deadband-deg") map_cfg.deadband_deg = std::stof(needVal("--deadband-deg"));
        else if (arg == "--max-step-deg") map_cfg.max_step_deg = std::stof(needVal("--max-step-deg"));
        else if (arg == "--out-of-range") {
            const std::string p = needVal("--out-of-range");
            if (p == "clamp") map_cfg.out_of_range_policy = luma::algo::DoaOutOfRangePolicy::kClamp;
            else if (p == "reject") map_cfg.out_of_range_policy = luma::algo::DoaOutOfRangePolicy::kReject;
            else {
                std::cerr << "Invalid --out-of-range: " << p << "\n";
                return 2;
            }
        } else if (arg == "--reject-rear-margin")
            map_cfg.reject_rear_margin_deg = std::stof(needVal("--reject-rear-margin"));
        else if (arg == "--max-speed-dps")
            map_cfg.max_yaw_speed_deg_per_sec = std::stof(needVal("--max-speed-dps"));
        else if (arg == "--min-duration-ms")
            map_cfg.min_duration_ms = static_cast<uint16_t>(std::stoul(needVal("--min-duration-ms")));
        else if (arg == "--min-score") min_score = std::stof(needVal("--min-score"));
        else if (arg == "--cooldown-ms") cooldown_ms = std::stoll(needVal("--cooldown-ms"));
        else if (arg == "--wake-phrase") wake_phrase = needVal("--wake-phrase");
        else if (arg == "--keyword-threshold")
            keyword_threshold = std::stoi(needVal("--keyword-threshold"));
        else if (arg == "--duration-sec") duration_sec = std::stoi(needVal("--duration-sec"));
        else if (arg == "--rounds") rounds = std::stoi(needVal("--rounds"));
        else if (arg == "--wait-doa-ms") wait_doa_ms = std::stoi(needVal("--wait-doa-ms"));
        else if (arg == "--round-interval-ms")
            round_interval_ms = std::stoi(needVal("--round-interval-ms"));
        else if (arg == "--tts-model-dir") tts_model_dir = needVal("--tts-model-dir");
        else if (arg == "--tts-device") tts_device = needVal("--tts-device");
        else if (arg == "--tts-gain") tts_gain = std::stof(needVal("--tts-gain"));
        else if (arg == "--tts-speed") tts_speed = std::stof(needVal("--tts-speed"));
        else if (arg == "--tts-threads") tts_threads = std::stoi(needVal("--tts-threads"));
        else if (arg == "--help" || arg == "-h") {
            printUsage(argv[0]);
            return 0;
        } else {
            std::cerr << "Unknown option: " << arg << "\n";
            printUsage(argv[0]);
            return 2;
        }
    }

    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    // 强制将软限位约束在硬件 SafetyGuard 硬红线 [-115°, +28°] 内
    const luma::safety::SafetyGuard guard{};
    const auto& lim = guard.limits();
    if (map_cfg.min_yaw_deg < lim.id1_min_deg || map_cfg.max_yaw_deg > lim.id1_max_deg) {
        std::cerr << "[WARN] Clamping requested yaw bounds [" << map_cfg.min_yaw_deg << ", "
                  << map_cfg.max_yaw_deg << "] to SafetyGuard hard limits ["
                  << lim.id1_min_deg << ", " << lim.id1_max_deg << "]\n";
        map_cfg.min_yaw_deg = std::max(map_cfg.min_yaw_deg, lim.id1_min_deg);
        map_cfg.max_yaw_deg = std::min(map_cfg.max_yaw_deg, lim.id1_max_deg);
    }
    const luma::algo::DoaYawMapper mapper(map_cfg);

    // 1. 启动聆构 R1 DOA 串口源
    auto doa_transport = std::make_shared<luma::hal::PosixSerialTransport>(doa_serial, doa_baud);
    luma::perception::LinggouDoaSourceConfig doa_cfg{};
    doa_cfg.min_score = min_score;
    doa_cfg.cooldown_ms = cooldown_ms;
    doa_cfg.auto_handshake_ack = true;

    luma::perception::LinggouDoaSource doa_src(doa_transport, doa_cfg);

    std::mutex ev_mu;
    std::condition_variable ev_cv;
    std::vector<luma::perception::linggou::WakeupEvent> pending_events;

    if (const auto st = doa_src.start([&](const luma::perception::linggou::WakeupEvent& ev) {
            {
                std::lock_guard<std::mutex> lock(ev_mu);
                pending_events.push_back(ev);
            }
            ev_cv.notify_all();
        });
        !st.ok()) {
        std::cerr << "[FAIL] LinggouDoaSource::start(" << doa_serial << "): " << st.message << "\n";
        return 1;
    }

    std::cout << "[INIT] DOA serial=" << doa_serial << " baud=" << doa_baud
              << " mode=" << mode << " exec=" << (execute ? "EXECUTE" : "DRY-RUN")
              << " zero_offset=" << map_cfg.zero_offset_deg << " sign=" << map_cfg.angle_sign
              << " bounds=[" << map_cfg.min_yaw_deg << ", " << map_cfg.max_yaw_deg << "]deg"
              << " max_step=" << map_cfg.max_step_deg << "deg"
              << " rear_margin=" << map_cfg.reject_rear_margin_deg << "deg\n";

    // 等待短暂握手窗口（若模块刚上电）
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    if (query_version) {
        std::string ver;
        if (const auto vst = doa_src.requestFirmwareVersion(ver, 2000); vst.ok()) {
            std::cout << "[R1-VERSION] " << ver << "\n";
        } else {
            std::cerr << "[WARN] requestFirmwareVersion: " << vst.message << "\n";
        }
    }

    // Mode A: 写入自定义唤醒词（0x05 wakeup_keywords，threshold 强制字符串）
    if (mode == "set-keyword") {
        std::string ack_content;
        std::cout << "[SET-KEYWORD] Writing keyword=\"" << wake_phrase
                  << "\" threshold=\"" << keyword_threshold << "\" to " << doa_serial << "...\n";
        const auto st = doa_src.setWakeupKeyword(wake_phrase, keyword_threshold, ack_content, 3000);
        doa_src.stop();
        if (!st.ok()) {
            std::cerr << "[FAIL] setWakeupKeyword: " << st.message << "\n";
            return 1;
        }
        std::cout << "[OK] R1 ack: " << ack_content << "\n"
                  << "[IMPORTANT] Please power-cycle the 6-mic array so \"" << wake_phrase
                  << "\" takes effect (retained across power-off).\n";
        return 0;
    }

    // 2. 按需连接 NexArm（listen 或 --no-arm 不开机械臂串口）
    const bool need_arm = !no_arm && (mode == "track" || mode == "self-test");
    std::unique_ptr<luma::hal::PosixSerialTransport> arm_transport;
    std::unique_ptr<luma::execution::NexArmDriver> arm_driver;
    luma::core::ArmStateMsg origin_state{};
    float current_yaw_deg = 0.0f;
    bool has_arm_origin = false;

    if (need_arm) {
        arm_transport = std::make_unique<luma::hal::PosixSerialTransport>(arm_serial, arm_baud);
        arm_driver = std::make_unique<luma::execution::NexArmDriver>(*arm_transport, guard);
        if (const auto st = arm_driver->connect(); !st.ok()) {
            std::cerr << "[FAIL] NexArm connect(" << arm_serial << "): " << st.message << "\n";
            doa_src.stop();
            return 1;
        }
        uint16_t mv = 0;
        if (arm_driver->getBatteryVoltageMv(mv, 1000).ok()) {
            std::cout << "[ARM] Supply Voltage=" << mv << "mV ("
                      << std::fixed << std::setprecision(2) << (static_cast<double>(mv) / 1000.0)
                      << "V)\n";
        }
        if (const auto st = readArmStateWithRetry(*arm_driver, origin_state); !st.ok()) {
            std::cerr << "[FAIL] NexArm getCurrentState (after ISS-002 retry): " << st.message
                      << "\n";
            arm_driver->disconnect();
            doa_src.stop();
            return 1;
        }
        has_arm_origin = true;
        current_yaw_deg = luma::algo::DoaYawMapper::pulseToYawDeg(origin_state.servo_pulses[0]);
        printArmState("[ARM-ORIGIN]", origin_state);

        const float init_reach = luma::safety::SafetyGuard::computeHorizontalRadiusMm(
            origin_state.gripper_pose.x_mm, origin_state.gripper_pose.y_mm);
        if (init_reach > luma::execution::NexArmDriver::kLowTorqueFoldbackMaxRadiusMm) {
            std::cerr << "[WARN] Current arm reach R=" << init_reach
                      << "mm exceeds 250mm low-torque comfort zone (ISS-015)! "
                      << "Consider parking compactly before long sessions.\n";
        }

        // 启动时做一次 SafetyGuard 墙侧拦截自检（零运动）
        const int16_t wall_test_pulse = luma::algo::DoaYawMapper::yawDegToPulse(30.0f);
        const auto wall_st = guard.validateSingleServo(1, wall_test_pulse, 800);
        std::cout << "[GUARD-CHECK] +30.0deg (pulse=" << wall_test_pulse << ") -> "
                  << luma::core::errorCodeName(wall_st.code) << " (expected kSafetyViolation)\n";

        // 实机坑点：NexArm V1.0.2 单舵机指令 0x33 在卸力态不会自动上电锁止，
        // 仅在显式 --execute 模式下先发 0x3D setTorque(true) 使能底座力矩（--dry-run 保持零写）。
        if (execute) {
            if (const auto tq_st = arm_driver->setTorque(true); !tq_st.ok()) {
                std::cerr << "[FAIL] NexArm setTorque(true): " << tq_st.message << "\n";
                arm_driver->disconnect();
                doa_src.stop();
                return 1;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(150));
            std::cout << "[ARM] Torque enabled (0x3D=1) for --execute single-servo turns.\n";
        }
    }

    uint64_t total_doa_handled = 0;
    uint64_t total_moves_planned = 0;
    uint64_t total_moves_executed = 0;
    uint64_t total_readback_ok = 0;

    auto handleDoaEvent = [&](const luma::perception::linggou::WakeupEvent& ev) {
        ++total_doa_handled;
        const auto plan = mapper.planTurn(ev.angle_deg, current_yaw_deg);
        const auto g_st =
            guard.validateSingleServo(1, plan.target_id1_pulse, plan.duration_ms);

        std::cout << "[DOA #" << total_doa_handled << "] raw=" << std::fixed
                  << std::setprecision(1) << ev.angle_deg << "deg beam=" << ev.beam
                  << " phys=" << ev.physical << " score=" << ev.score
                  << " kw=\"" << ev.keyword << "\""
                  << " -> rel=" << plan.relative_deg << "deg unclamped="
                  << plan.unclamped_target_yaw_deg << "deg cur=" << current_yaw_deg
                  << "deg(" << plan.current_id1_pulse << ") tgt=" << plan.target_yaw_deg
                  << "deg(" << plan.target_id1_pulse << ") delta=" << plan.delta_yaw_deg
                  << "deg dur=" << plan.duration_ms << "ms status="
                  << luma::algo::doaPlanStatusName(plan.status)
                  << " clamped=" << (plan.clamped ? 1 : 0)
                  << " step_lim=" << (plan.step_limited ? 1 : 0)
                  << " guard=" << luma::core::errorCodeName(g_st.code)
                  << " [" << (execute && need_arm ? "EXEC" : "DRY-RUN") << "]\n"
                  << std::flush;

        if (!plan.should_move) {
            return;
        }
        ++total_moves_planned;
        if (!g_st.ok()) {
            std::cerr << "[GUARD-BLOCK] Rejected target pulse=" << plan.target_id1_pulse
                      << " (" << g_st.message << "), 0 bytes written.\n";
            return;
        }
        if (execute && arm_driver != nullptr) {
            int16_t actual_pulse = plan.target_id1_pulse;
            int16_t pulse_err = 0;
            const bool ok = executeSafeId1Turn(*arm_driver, plan.target_id1_pulse,
                                               plan.duration_ms, actual_pulse, pulse_err);
            ++total_moves_executed;
            if (ok) {
                ++total_readback_ok;
                current_yaw_deg = luma::algo::DoaYawMapper::pulseToYawDeg(actual_pulse);
                std::cout << "[EXEC-OK] ID1 actual=" << actual_pulse
                          << " (yaw=" << std::fixed << std::setprecision(1) << current_yaw_deg
                          << "deg, err=" << pulse_err << " pulses)\n"
                          << std::flush;
            }
        }
    };

    int exit_code = 0;

    if (mode == "listen" || mode == "track") {
        std::cout << "[RUN] Waiting for DOA wakeup events (duration=" << duration_sec
                  << "s, Ctrl+C to stop)...\n"
                  << std::flush;
        const auto t_start = luma::core::steadyNowMs();
        while (g_stop == 0) {
            if (duration_sec > 0 &&
                (luma::core::steadyNowMs() - t_start) >= static_cast<int64_t>(duration_sec) * 1000) {
                break;
            }
            std::vector<luma::perception::linggou::WakeupEvent> batch;
            {
                std::unique_lock<std::mutex> lock(ev_mu);
                ev_cv.wait_for(lock, std::chrono::milliseconds(100), [&]() {
                    return g_stop != 0 || !pending_events.empty();
                });
                batch.swap(pending_events);
            }
            for (const auto& ev : batch) {
                handleDoaEvent(ev);
            }
        }
    } else if (mode == "self-test") {
#if !defined(LUMA_HAS_ALSA) || !defined(LUMA_HAS_SHERPA_ONNX)
        (void)tts_model_dir;
        (void)tts_device;
        (void)tts_gain;
        (void)tts_speed;
        (void)tts_threads;
        (void)rounds;
        (void)wait_doa_ms;
        (void)round_interval_ms;
        std::cerr << "[FAIL] --mode self-test requires LUMA_ENABLE_ALSA=ON and "
                     "LUMA_ENABLE_SHERPA_ONNX=ON\n";
        exit_code = 1;
#else
        if (tts_model_dir.empty()) {
            std::cerr << "[FAIL] --tts-model-dir is required for --mode self-test\n";
            exit_code = 2;
        } else {
            auto tts_engine = std::make_shared<luma::execution::SherpaTtsEngine>();
            luma::execution::SherpaTtsConfig scfg{};
            scfg.model_dir = tts_model_dir;
            scfg.num_threads = tts_threads;
            scfg.speed = tts_speed;
            if (const auto st = tts_engine->init(scfg); !st.ok()) {
                std::cerr << "[FAIL] SherpaTtsEngine::init: " << st.message << "\n";
                exit_code = 1;
            } else {
                auto play_dev = std::make_shared<luma::hal::AlsaAudioDevice>();
                luma::execution::AsyncTtsConfig tcfg{};
                tcfg.audio_cfg.device_name = tts_device;
                tcfg.audio_cfg.enable_es8388_i2c_fix = false;  // USB speaker: never touch i2c-7
                tcfg.gain = tts_gain;
                tcfg.close_when_idle = true;

                luma::execution::AsyncTtsSpeaker speaker(tts_engine, play_dev, tcfg);
                if (const auto sp_st = speaker.start(); !sp_st.ok()) {
                    std::cerr << "[FAIL] AsyncTtsSpeaker::start: " << sp_st.message << "\n";
                    exit_code = 1;
                } else {
                    int hits = 0;
                    int64_t latency_sum_ms = 0;
                    int64_t latency_max_ms = 0;
                    std::vector<float> hit_angles;

                    for (int r = 1; r <= rounds && g_stop == 0; ++r) {
                        {
                            std::lock_guard<std::mutex> lock(ev_mu);
                            pending_events.clear();
                        }
                        const auto t_enq = luma::core::steadyNowMs();
                        const uint64_t expected_spoken = speaker.stats().spoken_count + 1U;
                        if (const auto eq_st = speaker.enqueue(wake_phrase, false); !eq_st.ok()) {
                            std::cerr << "[FAIL] Round " << r << " enqueue: " << eq_st.message
                                      << "\n";
                            break;
                        }
                        std::cout << "\n[SELF-TEST " << r << "/" << rounds
                                  << "] Playing \"" << wake_phrase << "\" on " << tts_device
                                  << " (gain=" << tts_gain << ")...\n"
                                  << std::flush;

                        // 等待 DOA 串口收到唤醒帧（同时确保播报结束再动机械臂，避免 USB Hub 争用）
                        std::optional<luma::perception::linggou::WakeupEvent> matched;
                        const auto deadline = t_enq + wait_doa_ms;
                        while (g_stop == 0 && luma::core::steadyNowMs() < deadline) {
                            std::unique_lock<std::mutex> lock(ev_mu);
                            if (!pending_events.empty()) {
                                matched = pending_events.front();
                                pending_events.erase(pending_events.begin());
                                break;
                            }
                            ev_cv.wait_for(lock, std::chrono::milliseconds(50));
                        }

                        // 等待 USB 喇叭播报完成再发送机械臂串口指令（ISS-016 防 Hub 并发丢包）
                        const auto sp_wait_end = luma::core::steadyNowMs() + 5000;
                        while (g_stop == 0 && luma::core::steadyNowMs() < sp_wait_end) {
                            const auto s = speaker.stats();
                            if (s.spoken_count >= expected_spoken && !speaker.isSpeaking()) {
                                break;
                            }
                            if (s.audio_errors + s.synth_errors > 0 && !speaker.isSpeaking()) {
                                break;
                            }
                            std::this_thread::sleep_for(std::chrono::milliseconds(20));
                        }

                        if (matched.has_value()) {
                            ++hits;
                            const int64_t lat = matched->timestamp_ms - t_enq;
                            latency_sum_ms += lat;
                            latency_max_ms = std::max(latency_max_ms, lat);
                            hit_angles.push_back(matched->angle_deg);
                            std::cout << "[SELF-TEST " << r << "/" << rounds
                                      << "] HIT latency_ms=" << lat << "\n";
                            handleDoaEvent(*matched);
                        } else {
                            std::cout << "[SELF-TEST " << r << "/" << rounds
                                      << "] MISS (timeout " << wait_doa_ms << "ms)\n";
                        }

                        if (r < rounds && g_stop == 0 && round_interval_ms > 0) {
                            std::this_thread::sleep_for(
                                std::chrono::milliseconds(round_interval_ms));
                        }
                    }

                    const auto sp_stats = speaker.stats();
                    speaker.stop();

                    float angle_spread = 0.0f;
                    if (hit_angles.size() >= 2U) {
                        const auto [mn, mx] =
                            std::minmax_element(hit_angles.begin(), hit_angles.end());
                        angle_spread = *mx - *mn;
                    }
                    const double avg_lat =
                        (hits > 0) ? (static_cast<double>(latency_sum_ms) / hits) : 0.0;
                    std::cout << "\n[SELF-TEST-SUMMARY] hits=" << hits << "/" << rounds
                              << " avg_lat_ms=" << std::fixed << std::setprecision(1) << avg_lat
                              << " max_lat_ms=" << latency_max_ms
                              << " angle_spread_deg=" << angle_spread
                              << " tts_spoken=" << sp_stats.spoken_count
                              << " tts_err=" << (sp_stats.audio_errors + sp_stats.synth_errors)
                              << "\n";
                    if (hits == 0 || sp_stats.audio_errors > 0 || sp_stats.synth_errors > 0) {
                        exit_code = 1;
                    }
                }
            }
        }
#endif
    } else {
        std::cerr << "[FAIL] Unknown --mode: " << mode << "\n";
        exit_code = 2;
    }

    // 3. 可选安全归回启动时的原始 ID1 脉冲
    if (execute && return_origin && has_arm_origin && arm_driver != nullptr &&
        total_moves_executed > 0) {
        if (hold_ms > 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(hold_ms));
        }
        std::cout << "[RETURN] Returning ID1 to origin pulse=" << origin_state.servo_pulses[0]
                  << " (1200ms)...\n";
        int16_t actual_p = 0;
        int16_t err_p = 0;
        (void)executeSafeId1Turn(*arm_driver, origin_state.servo_pulses[0], 1200, actual_p, err_p);
    }

    const auto ds = doa_src.stats();
    doa_src.stop();
    if (arm_driver != nullptr) {
        arm_driver->disconnect();
    }

    std::cout << "[SUMMARY] mode=" << mode << " exec=" << (execute ? 1 : 0)
              << " doa_events=" << total_doa_handled
              << " frames=" << ds.frames_parsed
              << " handshake_acks=" << ds.handshake_acks_sent
              << " checksum_err=" << ds.checksum_errors
              << " noise_skipped=" << ds.noise_bytes_skipped
              << " moves_planned=" << total_moves_planned
              << " moves_exec=" << total_moves_executed
              << " readback_ok=" << total_readback_ok << "\n";
    return exit_code;
}
