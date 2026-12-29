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
#include "luma/algo/visual_servo.hpp"
#include "luma/cognition/agent_harness.hpp"
#include "luma/core/inproc_event_bus.hpp"
#include "luma/core/types.hpp"
#include "luma/perception/vision_types.hpp"
#include "luma/safety/safety_guard.hpp"
#include "luma/skills/reading_assist_skill.hpp"
#include "luma/skills/reading_assist_sm.hpp"
#include "luma/skills/skill_registry.hpp"

namespace luma::app {

// ============================================================================
// IArmExecutor：执行层统一抽象接口（MockArmExecutor 与 NexArmExecutor 无感切换）
// ============================================================================
class IArmExecutor {
public:
    virtual ~IArmExecutor() = default;

    virtual core::Status executeCommand(const core::SkillCmdMsg& cmd,
                                        core::SkillCmdAckMsg& out_ack) = 0;
    virtual core::Status executeServoStep(const core::BookOffsetMsg& offset) = 0;
    virtual core::ArmPose currentPose() const = 0;
    virtual uint8_t currentLightPercent() const = 0;
};

// ============================================================================
// MockArmExecutor：PC/WSL 无硬件全栈闭环仿真执行器（内置 L3 SafetyGuard 最终门禁）
// ============================================================================
class MockArmExecutor final : public IArmExecutor {
public:
    explicit MockArmExecutor(const safety::SafetyLimits& limits = {},
                             algo::VisualServoConfig servo_cfg = {}) noexcept;

    core::Status executeCommand(const core::SkillCmdMsg& cmd,
                                core::SkillCmdAckMsg& out_ack) override;
    core::Status executeServoStep(const core::BookOffsetMsg& offset) override;
    core::ArmPose currentPose() const override;
    uint8_t currentLightPercent() const override;

    bool isTrackingActive() const;
    uint64_t servoSteps() const;
    std::string lastTts() const;
    std::vector<core::SkillCmdMsg> executedCommands() const;

private:
    safety::SafetyGuard guard_;
    algo::VisualServoController servo_;
    mutable std::mutex mu_;
    core::ArmPose home_pose_{93.0f, 0.0f, 149.0f, -28.4f, 0.0f, -30.0f};
    core::ArmPose pose_{93.0f, 0.0f, 149.0f, -28.4f, 0.0f, -30.0f};
    uint8_t light_percent_ = 0;
    bool tracking_active_ = false;
    uint64_t servo_steps_ = 0;
    std::string last_tts_;
    std::vector<core::SkillCmdMsg> cmds_;
};

// ============================================================================
// InProcApp：--mode=inproc 单进程全栈装配总线（串联感知 -> 状态机 -> Harness -> 执行）
// ============================================================================
struct InProcAppConfig {
    skills::ReadingAssistConfig reading_cfg{};
    cognition::HarnessConfig harness_cfg{};
    cognition::RuleFallbackConfig fallback_cfg{};
    algo::DebounceConfig reading_debounce_cfg{3000, 1500};
    float lux_override = -1.0f;          // <0 表示未接 BH1750 硬件照度计（由 treat_missing_lux_as_dark 控制）
    int64_t tick_interval_ms = 50;       // 大脑事件泵周期 tick 间隔
    int64_t servo_min_interval_ms = 80;  // 快环伺服最小间隔 (~12.5Hz 非阻塞限频，CS-007)
    int64_t safety_review_delay_ms = 5000;  // 物理安全熔断后触发全景复检的等待时间
    bool enable_auto_tick = true;        // 虚拟时钟 E2E 测试可关闭自动 tick，改由 pushTick() 确定性推进
};

struct AppStats {
    uint64_t scenes_processed = 0;
    uint64_t desk_objects_processed = 0;
    uint64_t wrist_targets_processed = 0;
    uint64_t cmds_dispatched = 0;
    uint64_t vlm_requests = 0;
    uint64_t vlm_results = 0;
    uint64_t safety_events = 0;
    uint64_t servo_steps = 0;
};

class InProcApp {
public:
    InProcApp(const safety::SafetyLimits& safety_limits,
              std::shared_ptr<IArmExecutor> executor,
              std::shared_ptr<cognition::IModelProvider> primary_vlm = nullptr,
              InProcAppConfig cfg = {},
              cognition::ClockFn clock_fn = {});
    ~InProcApp();

    InProcApp(const InProcApp&) = delete;
    InProcApp& operator=(const InProcApp&) = delete;

    core::Status start();
    void stop();
    bool isRunning() const noexcept { return running_.load(std::memory_order_acquire); }

    // 启动前向 SkillRegistry 注册额外 V2 顶层技能（线程安全：仅允许在 start() 前注册）
    core::Status registerSkill(std::unique_ptr<skills::ISkill> skill);

    // 非阻塞输入入口（线程安全）
    void pushRawDetections(std::vector<perception::Detection> dets,
                           core::SteadyMs now_ms,
                           uint8_t camera_id = 0);
    void pushSceneState(core::SceneStateMsg scene);
    void pushDeskObjects(const core::DeskObjectsMsg& objects);
    void pushWristTargetOffset(const core::BookOffsetMsg& offset);
    void pushBookOffset(const core::BookOffsetMsg& offset);
    void pushVoiceCommand(const skills::VoiceCommandEvent& voice);
    void pushSafetyEvent(const core::SafetyEventMsg& safety_ev);
    void pushSafetyCleared(core::SteadyMs now_ms);
    void pushTick(core::SteadyMs now_ms);

    // 可观测状态查询
    skills::ReadingState currentState() const noexcept {
        return cached_state_.load(std::memory_order_acquire);
    }
    std::string activeSkillName() const;
    std::string activeSkillStateName() const;
    skills::SkillRegistryStats registryStats() const;
    bool isTrackingActive() const noexcept {
        return tracking_active_.load(std::memory_order_acquire);
    }
    uint64_t processedEventCount() const noexcept {
        return processed_events_.load(std::memory_order_acquire);
    }
    AppStats stats() const;
    core::InProcEventBus& bus() noexcept { return bus_; }

private:
    struct RawDetectionsEvent {
        std::vector<perception::Detection> dets;
        core::SteadyMs now_ms = 0;
        uint8_t camera_id = 0;
    };
    struct VlmResultEvent {
        skills::VlmConfirmResult result;
        core::SteadyMs now_ms = 0;
    };
    struct TickEvent {
        core::SteadyMs now_ms = 0;
    };
    struct SafetyClearedEvent {
        core::SteadyMs now_ms = 0;
    };
    struct WristTargetEvent {
        core::BookOffsetMsg offset{};
    };

    using BrainEvent = std::variant<RawDetectionsEvent,
                                    core::SceneStateMsg,
                                    core::DeskObjectsMsg,
                                    WristTargetEvent,
                                    skills::VoiceCommandEvent,
                                    VlmResultEvent,
                                    core::SafetyEventMsg,
                                    SafetyClearedEvent,
                                    TickEvent>;

    void enqueueEvent(BrainEvent ev, bool high_priority = false);
    void brainLoop();
    void handleSceneOnBrainThread(core::SceneStateMsg scene);
    void dispatchOutputs(skills::SkillStepOutput initial_out, core::SteadyMs now_ms);
    void syncObservableSkillState();
    core::SteadyMs nowMs() const;

    static skills::VlmIntent toSkillIntent(cognition::ModelIntent intent) noexcept;

    InProcAppConfig cfg_;
    cognition::ClockFn clock_fn_;
    core::InProcEventBus bus_;
    safety::SafetyGuard safety_guard_;
    std::shared_ptr<IArmExecutor> executor_;
    cognition::AgentHarness harness_;

    // 严格由 brain_thread_ 独占访问，零内部互斥锁（ADR-V2-001）
    skills::SkillRegistry registry_;
    skills::ReadingAssistSkill* reading_skill_ = nullptr;  // 非拥有指针，生命周期归 registry_
    algo::TimeDebouncer reading_debouncer_;

    std::atomic<bool> running_{false};
    std::atomic<skills::ReadingState> cached_state_{skills::ReadingState::kIdle};
    std::atomic<bool> tracking_active_{false};
    std::atomic<uint64_t> processed_events_{0};

    std::mutex event_mu_;
    std::condition_variable event_cv_;
    std::deque<BrainEvent> high_prio_queue_;  // SafetyEvent / VoiceStop 高优插队队列
    std::deque<BrainEvent> event_queue_;
    std::thread brain_thread_;

    std::mutex servo_mu_;
    core::SteadyMs last_servo_ms_ = 0;

    mutable std::mutex stats_mu_;
    AppStats stats_{};
    std::string cached_active_skill_;
    std::string cached_active_skill_state_ = "kIdle";
    skills::SkillRegistryStats cached_registry_stats_{};
};

}  // namespace luma::app
