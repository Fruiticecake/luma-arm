#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <variant>
#include <vector>

#include "luma/algo/debouncer.hpp"
#include "luma/algo/doa_yaw_mapper.hpp"
#include "luma/algo/homography_mapper.hpp"
#include "luma/algo/visual_servo.hpp"
#include "luma/app/inproc_app.hpp"
#include "luma/app/motion_watchdog.hpp"
#include "luma/cognition/agent_harness.hpp"
#include "luma/core/shm_frame_pool.hpp"
#include "luma/core/types.hpp"
#include "luma/core/uds_message_bus.hpp"
#include "luma/execution/nexarm_driver.hpp"
#include "luma/execution/tts_engine.hpp"
#include "luma/hal/lcus_relay_light.hpp"
#include "luma/hal/posix_serial_transport.hpp"
#include "luma/perception/linggou_doa_source.hpp"
#include "luma/safety/night_guard.hpp"
#include "luma/safety/safety_guard.hpp"
#include "luma/skills/pick_place_skill.hpp"
#include "luma/skills/post_reading_curiosity_skill.hpp"
#include "luma/skills/reading_assist_skill.hpp"
#include "luma/skills/skill_registry.hpp"

namespace luma::app {

// ============================================================================
// 1. MotionDaemon：luma-motiond（UDS Hub + 控臂/台灯 + L3 安全门禁 + 1B 看门狗）
// ============================================================================
struct MotionDaemonConfig {
    std::string socket_path = "/tmp/luma_bus.sock";
    int64_t watchdog_timeout_ms = 500;
    int64_t arm_state_interval_ms = 50;
    int64_t servo_min_interval_ms = 80;
    bool mock_mode = true;
    bool sim_silent = false;
    bool execute = false;
    std::string serial_port = "/dev/ttyUSB0";
    uint32_t serial_baud = 1000000;
    std::string relay_port;
    uint32_t relay_baud = 9600;
    safety::SafetyLimits safety_limits{};
    algo::VisualServoConfig servo_cfg{};

    // kLookAtYaw 闭环读回与低力矩姿态护栏参数（ISS-015/016/017）
    float look_at_max_radius_mm = execution::NexArmDriver::kLowTorqueFoldbackMaxRadiusMm;
    int64_t look_at_settle_ms = 250;
    int16_t look_at_max_pulse_err = 35;
    int look_at_max_attempts = 2;
    int look_at_readback_timeout_ms = 1000;
    std::shared_ptr<hal::ITransport> arm_transport_override;
};

struct MotionDaemonStats {
    uint64_t look_at_cmds = 0;
    uint64_t look_at_foldbacks = 0;
    uint64_t look_at_retries = 0;
    uint64_t look_at_readback_ok = 0;
    uint64_t look_at_readback_fail = 0;
};

class MotionDaemon final {
public:
    explicit MotionDaemon(MotionDaemonConfig cfg = {});
    ~MotionDaemon();

    MotionDaemon(const MotionDaemon&) = delete;
    MotionDaemon& operator=(const MotionDaemon&) = delete;

    core::Status start();
    void stop();
    bool isRunning() const noexcept { return running_.load(std::memory_order_acquire); }

    core::UdsHubStats hubStats() const { return hub_.stats(); }
    MotionDaemonStats motionStats() const;
    bool isBrainFaultLatched() const noexcept { return watchdog_.isBrainFaultLatched(); }
    bool isVisionDegraded() const noexcept { return watchdog_.isVisionDegraded(); }
    bool isAudioDegraded() const noexcept { return watchdog_.isAudioDegraded(); }

private:
    void controlLoop();
    void handleSkillCmd(const core::SkillCmdMsg& cmd);
    void handleBookOffset(const core::BookOffsetMsg& offset);
    void applyWatchdogAction(const WatchdogAction& action);
    void publishArmStateSnapshot(core::SteadyMs now_ms);

    MotionDaemonConfig cfg_;
    core::UdsHub hub_;
    MotionWatchdog watchdog_;

    std::shared_ptr<hal::ITransport> arm_transport_;
    std::unique_ptr<execution::NexArmDriver> arm_driver_;
    std::shared_ptr<hal::PosixSerialTransport> relay_serial_;
    std::unique_ptr<hal::LcusRelayLight> relay_;
    std::shared_ptr<IArmExecutor> executor_;
    std::shared_ptr<MotionDaemonStats> motion_stats_ = std::make_shared<MotionDaemonStats>();
    mutable std::mutex motion_stats_mu_;

    std::mutex exec_mu_;
    std::atomic<bool> tracking_active_{false};
    core::SteadyMs last_servo_ms_ = 0;

    std::mutex head_mu_;
    core::HeadPoseMsg latest_head_{};

    std::mutex queue_mu_;
    std::condition_variable queue_cv_;
    std::deque<core::SkillCmdMsg> pending_cmds_;
    std::vector<core::BusSubscription> subs_;

    std::atomic<bool> running_{false};
    std::thread ctrl_thread_;
};

// ============================================================================
// 2. BrainDaemon：luma-braind（SkillRegistry + 2A 输出分流 + 3A SHM 自愈重挂）
// ============================================================================
struct BrainDaemonConfig {
    std::string socket_path = "/tmp/luma_bus.sock";
    std::string global_shm_name = "/luma_shm_global";
    std::string wrist_shm_name = "/luma_shm_wrist";
    int64_t heartbeat_interval_ms = 100;
    int64_t tick_interval_ms = 50;
    bool enable_curiosity = true;
    bool enable_pick_place = false;
    bool sim_silent = false;
    std::string homography_path;
    algo::HomographyMapper homography_override{};
    bool clear_latch_on_start = true;
    float lux_override = -1.0f;
    skills::ReadingAssistConfig reading_cfg{};
    skills::PostReadingCuriosityConfig curiosity_cfg{};
    skills::PickPlaceConfig pick_place_cfg{};
    algo::DebounceConfig reading_debounce_cfg{3000, 1500};
    cognition::HarnessConfig harness_cfg{};
    cognition::RuleFallbackConfig fallback_cfg{};
    safety::SafetyLimits safety_limits{};
};

struct BrainDaemonStats {
    uint64_t scenes_processed = 0;
    uint64_t desk_objects_processed = 0;
    uint64_t wrist_targets_processed = 0;
    uint64_t pick_place_objects_tidied = 0;
    uint64_t motion_cmds_sent = 0;
    uint64_t tts_cmds_sent = 0;
    uint64_t shm_frames_read = 0;
    uint64_t shm_reattaches = 0;
    uint32_t wrist_writer_pid = 0;
    uint32_t global_writer_pid = 0;
    std::string active_skill;
    std::string active_skill_state = "kIdle";
};

class BrainDaemon final {
public:
    explicit BrainDaemon(BrainDaemonConfig cfg = {});
    ~BrainDaemon();

    BrainDaemon(const BrainDaemon&) = delete;
    BrainDaemon& operator=(const BrainDaemon&) = delete;

    core::Status start();
    void stop();
    bool isRunning() const noexcept { return running_.load(std::memory_order_acquire); }
    BrainDaemonStats stats() const;

private:
    struct VlmResultEvent {
        skills::VlmConfirmResult result;
        core::SteadyMs now_ms = 0;
    };
    struct TickEvent {
        core::SteadyMs now_ms = 0;
    };
    struct VisionRestartEvent {
        uint32_t hb_seq = 0;
    };
    struct WristTargetEvent {
        core::BookOffsetMsg offset{};
    };

    using BrainEvent = std::variant<core::SceneStateMsg,
                                    core::DeskObjectsMsg,
                                    WristTargetEvent,
                                    core::ArmStateMsg,
                                    skills::VoiceCommandEvent,
                                    VlmResultEvent,
                                    core::SkillCmdAckMsg,
                                    core::SafetyEventMsg,
                                    VisionRestartEvent,
                                    TickEvent>;

    void enqueueEvent(BrainEvent ev, bool high_priority = false);
    void brainLoop();
    void heartbeatLoop();
    void handleSceneOnBrainThread(core::SceneStateMsg scene);
    void dispatchOutputs(skills::SkillStepOutput initial_out, core::SteadyMs now_ms);
    void syncBrainStatsSnapshot();
    void ensureShmAttached(uint8_t camera_id, bool force_recheck);
    void verifyShmKeyframe(const core::SceneStateMsg& scene);
    void publishClearLatchHandshake(core::SteadyMs now_ms);

    BrainDaemonConfig cfg_;
    safety::SafetyGuard safety_guard_;
    cognition::AgentHarness harness_;
    core::UdsClientBus bus_;
    skills::SkillRegistry registry_;
    skills::ReadingAssistSkill* reading_skill_ = nullptr;
    skills::PickPlaceSkill* pick_place_skill_ = nullptr;
    algo::TimeDebouncer reading_debouncer_;

    std::unique_ptr<core::ShmFramePool> global_shm_;
    std::unique_ptr<core::ShmFramePool> wrist_shm_;
    uint32_t last_seen_frame_seq_[2] = {0, 0};
    std::atomic<uint32_t> last_vision_hb_seq_{0};
    std::atomic<bool> was_bus_connected_{false};

    std::mutex event_mu_;
    std::condition_variable event_cv_;
    std::deque<BrainEvent> high_prio_queue_;
    std::deque<BrainEvent> event_queue_;
    std::vector<core::BusSubscription> subs_;

    std::atomic<bool> running_{false};
    std::thread brain_thread_;
    std::thread hb_thread_;

    mutable std::mutex stats_mu_;
    BrainDaemonStats stats_{};
};

// ============================================================================
// 3. VisionDaemon：luma-visiond（双 SHM 零拷贝写者 + 客观感知发布 + 10Hz 心跳）
// ============================================================================
struct VisionDaemonConfig {
    std::string socket_path = "/tmp/luma_bus.sock";
    std::string global_shm_name = "/luma_shm_global";
    std::string wrist_shm_name = "/luma_shm_wrist";
    int fps = 10;
    int64_t heartbeat_interval_ms = 100;
    bool mock_mode = true;
    bool sim_silent = false;
    std::string mock_scenario = "reading";  // reading | idle | phone | tidy
    uint32_t slot_count = 4;
    uint32_t slot_capacity = 64U * 1024U;
};

class VisionDaemon final {
public:
    explicit VisionDaemon(VisionDaemonConfig cfg = {});
    ~VisionDaemon();

    VisionDaemon(const VisionDaemon&) = delete;
    VisionDaemon& operator=(const VisionDaemon&) = delete;

    core::Status start();
    void stop();
    bool isRunning() const noexcept { return running_.load(std::memory_order_acquire); }

private:
    struct MockTidyObject {
        std::string label;
        float u_norm = 0.5f;
        float v_norm = 0.5f;
        float desk_x_mm = 220.0f;
        float desk_y_mm = 0.0f;
        bool picked = false;
    };

    void captureLoop();
    void heartbeatLoop();

    VisionDaemonConfig cfg_;
    std::unique_ptr<core::ShmFramePool> global_shm_;
    std::unique_ptr<core::ShmFramePool> wrist_shm_;
    core::UdsClientBus bus_;
    std::vector<core::BusSubscription> subs_;

    std::mutex tidy_mu_;
    core::ArmPose latest_arm_pose_{93.0f, 0.0f, 149.0f, -28.4f, 0.0f, -30.0f};
    std::vector<MockTidyObject> mock_tidy_objects_;

    std::atomic<bool> running_{false};
    std::thread cap_thread_;
    std::thread hb_thread_;
};

// ============================================================================
// 4. AudioDaemon：luma-audiod（独立语音故障域：TTS 异步播报/打断 + KWS 唤醒/急停）
// ============================================================================
struct AudioDaemonConfig {
    std::string socket_path = "/tmp/luma_bus.sock";
    int64_t heartbeat_interval_ms = 100;
    bool mock_mode = true;
    bool sim_silent = false;
    int64_t inject_wake_ms = -1;
    int64_t inject_stop_ms = -1;
    int64_t inject_resume_ms = -1;
    int64_t inject_tidy_ms = -1;
    std::string alsa_device = "hw:CARD=rockchipes8388,DEV=0";
    bool enable_es8388_i2c_fix = true;
    std::string tts_model_dir;
    float tts_gain = 1.0f;
    int32_t tts_threads = 4;

    // 聆构 R1 六麦 DOA 串口接入（doa_serial_port 非空或注入 doa_transport_override 时启用）
    std::string doa_serial_port;
    uint32_t doa_serial_baud = 115200;
    algo::DoaYawConfig doa_yaw_cfg{};
    float doa_min_score = 0.0f;
    int64_t doa_cooldown_ms = 800;
    bool doa_enable_half_duplex_gate = true;
    std::shared_ptr<hal::ITransport> doa_transport_override;
};

struct AudioDaemonStats {
    uint64_t tts_cmds_received = 0;
    uint64_t tts_cancelled = 0;
    uint64_t voice_events_sent = 0;
    uint64_t tts_spoken = 0;
    uint64_t doa_events_received = 0;
    uint64_t doa_events_rejected_rear = 0;
};

class AudioDaemon final {
public:
    explicit AudioDaemon(AudioDaemonConfig cfg = {});
    ~AudioDaemon();

    AudioDaemon(const AudioDaemon&) = delete;
    AudioDaemon& operator=(const AudioDaemon&) = delete;

    core::Status start();
    void stop();
    bool isRunning() const noexcept { return running_.load(std::memory_order_acquire); }
    AudioDaemonStats stats() const;

private:
    void workerLoop();
    void handleDoaWakeup(const perception::linggou::WakeupEvent& ev);

    AudioDaemonConfig cfg_;
    core::UdsClientBus bus_;
    std::shared_ptr<hal::IAudioDevice> audio_dev_;
    std::shared_ptr<execution::ITtsEngine> tts_engine_;
    std::unique_ptr<execution::AsyncTtsSpeaker> speaker_;
    std::unique_ptr<perception::LinggouDoaSource> doa_source_;
    algo::DoaYawMapper doa_mapper_;
    std::vector<core::BusSubscription> subs_;

    std::atomic<bool> running_{false};
    std::thread worker_thread_;

    mutable std::mutex stats_mu_;
    AudioDaemonStats stats_{};
};

}  // namespace luma::app
