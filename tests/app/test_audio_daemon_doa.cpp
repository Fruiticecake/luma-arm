#include "test_framework.hpp"

#include "luma/app/daemon_nodes.hpp"
#include "luma/core/types.hpp"
#include "luma/core/uds_message_bus.hpp"
#include "luma/execution/nexarm_protocol.hpp"
#include "luma/perception/linggou_doa_protocol.hpp"

#include <chrono>
#include <cmath>
#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

namespace {

class MockDoaSerialTransport final : public luma::hal::ITransport {
public:
    luma::core::Status open() override {
        std::lock_guard<std::mutex> lock(mu_);
        open_ = true;
        return luma::core::Status::Ok();
    }
    void close() override {
        {
            std::lock_guard<std::mutex> lock(mu_);
            open_ = false;
        }
        cv_.notify_all();
    }
    bool isOpen() const override {
        std::lock_guard<std::mutex> lock(mu_);
        return open_;
    }
    luma::core::Status writeAll(const uint8_t* data, std::size_t len) override {
        std::lock_guard<std::mutex> lock(mu_);
        if (!open_) {
            return luma::core::Status::Error(luma::core::ErrorCode::kNotConnected, "closed");
        }
        writes_.emplace_back(data, data + len);
        return luma::core::Status::Ok();
    }
    luma::core::Status readSome(uint8_t* buf, std::size_t max_len, int timeout_ms,
                                std::size_t& out_read) override {
        out_read = 0;
        std::unique_lock<std::mutex> lock(mu_);
        if (!open_) {
            return luma::core::Status::Error(luma::core::ErrorCode::kNotConnected, "closed");
        }
        if (rx_.empty()) {
            cv_.wait_for(lock, std::chrono::milliseconds(timeout_ms > 0 ? timeout_ms : 1),
                         [&]() { return !open_ || !rx_.empty(); });
        }
        if (!open_) {
            return luma::core::Status::Error(luma::core::ErrorCode::kNotConnected, "closed");
        }
        if (rx_.empty()) {
            return luma::core::Status::Error(luma::core::ErrorCode::kTimeout, "timeout");
        }
        while (out_read < max_len && !rx_.empty()) {
            buf[out_read++] = rx_.front();
            rx_.pop_front();
        }
        return luma::core::Status::Ok();
    }

    void pushRx(const std::vector<uint8_t>& bytes) {
        {
            std::lock_guard<std::mutex> lock(mu_);
            for (uint8_t b : bytes) {
                rx_.push_back(b);
            }
        }
        cv_.notify_all();
    }

private:
    mutable std::mutex mu_;
    std::condition_variable cv_;
    bool open_ = false;
    std::deque<uint8_t> rx_;
    std::vector<std::vector<uint8_t>> writes_;
};

// 模拟真实 NexArm V1.0.2 串口设备（解析 0x0B/0x08/0x3D/0x33，支持首包丢弃/滞后注入）
class MockNexArmSerialTransport final : public luma::hal::ITransport {
public:
    MockNexArmSerialTransport(luma::core::ArmPose init_pose, int16_t init_id1)
        : pose_(init_pose), id1_pulse_(init_id1) {}

    void setDropFirstSingleServo(bool drop) {
        std::lock_guard<std::mutex> lock(mu_);
        drop_first_single_servo_ = drop;
    }

    luma::core::Status open() override {
        std::lock_guard<std::mutex> lock(mu_);
        open_ = true;
        return luma::core::Status::Ok();
    }
    void close() override {
        {
            std::lock_guard<std::mutex> lock(mu_);
            open_ = false;
        }
        cv_.notify_all();
    }
    bool isOpen() const override {
        std::lock_guard<std::mutex> lock(mu_);
        return open_;
    }
    void flushInput() noexcept override {
        std::lock_guard<std::mutex> lock(mu_);
        rx_.clear();
    }

    luma::core::Status writeAll(const uint8_t* data, std::size_t len) override {
        std::lock_guard<std::mutex> lock(mu_);
        if (!open_) {
            return luma::core::Status::Error(luma::core::ErrorCode::kNotConnected, "closed");
        }
        std::vector<luma::execution::proto::Frame> frames;
        parser_.feed(data, len, frames);
        for (const auto& f : frames) {
            seen_cmds_.push_back(f.cmd);
            if (f.cmd == luma::execution::proto::kCmdSetTorque && f.payload.size() == 1U) {
                torque_enabled_ = (f.payload[0] != 0U);
            } else if (f.cmd == luma::execution::proto::kCmdCoordinateSet &&
                       f.payload.size() >= 12U) {
                torque_enabled_ = true;
                auto readI16 = [&](std::size_t off) -> int16_t {
                    return static_cast<int16_t>(static_cast<uint16_t>(f.payload[off]) |
                                                (static_cast<uint16_t>(f.payload[off + 1U]) << 8U));
                };
                // 0x08 字段顺序：pitch*10, x, y, z, roll, claw, time_ms
                pose_.pitch_deg = static_cast<float>(readI16(0)) / 10.0f;
                pose_.x_mm = static_cast<float>(readI16(2));
                pose_.y_mm = static_cast<float>(readI16(4));
                pose_.z_mm = static_cast<float>(readI16(6));
                pose_.roll_deg = static_cast<float>(readI16(8));
                pose_.claw_deg = static_cast<float>(readI16(10));
                id1_pulse_ = luma::algo::DoaYawMapper::yawDegToPulse(
                    luma::safety::SafetyGuard::computeBaseYawDeg(pose_.x_mm, pose_.y_mm));
                ++coord_set_count_;
            } else if (f.cmd == luma::execution::proto::kCmdArmServoSingle &&
                       f.payload.size() == 5U && f.payload[0] == 1U) {
                ++single_servo_count_;
                const int16_t target_p = static_cast<int16_t>(
                    static_cast<uint16_t>(f.payload[1]) |
                    (static_cast<uint16_t>(f.payload[2]) << 8U));
                last_single_servo_pulse_ = target_p;
                if (drop_first_single_servo_ && single_servo_count_ == 1) {
                    // 故意模拟 ISS-016 首包丢包：不更新 id1_pulse_
                } else {
                    id1_pulse_ = target_p;
                    const float r = std::hypot(pose_.x_mm, pose_.y_mm);
                    const float yaw_rad =
                        luma::algo::DoaYawMapper::pulseToYawDeg(target_p) * 0.0174532925f;
                    pose_.x_mm = r * std::cos(yaw_rad);
                    pose_.y_mm = -r * std::sin(yaw_rad);
                }
            } else if (f.cmd == luma::execution::proto::kCmdGetCurCoords) {
                std::vector<uint8_t> payload(24U, 0U);
                auto putI16 = [&](std::size_t off, int16_t v) {
                    payload[off] = static_cast<uint8_t>(static_cast<uint16_t>(v) & 0xFFU);
                    payload[off + 1U] =
                        static_cast<uint8_t>((static_cast<uint16_t>(v) >> 8U) & 0xFFU);
                };
                // 0x0B 字段顺序：x, y, z, pitch*10, roll, claw, servo[0..5]
                putI16(0, static_cast<int16_t>(std::lround(pose_.x_mm)));
                putI16(2, static_cast<int16_t>(std::lround(pose_.y_mm)));
                putI16(4, static_cast<int16_t>(std::lround(pose_.z_mm)));
                putI16(6, static_cast<int16_t>(std::lround(pose_.pitch_deg * 10.0f)));
                putI16(8, static_cast<int16_t>(std::lround(pose_.roll_deg)));
                putI16(10, static_cast<int16_t>(std::lround(pose_.claw_deg)));
                putI16(12, id1_pulse_);
                for (int i = 1; i < 6; ++i) {
                    putI16(12U + static_cast<std::size_t>(i) * 2U, 2048);
                }
                const auto reply = luma::execution::proto::encodeFrame(
                    luma::execution::proto::kSystemId,
                    luma::execution::proto::kCmdGetCurCoords, payload);
                for (uint8_t b : reply) {
                    rx_.push_back(b);
                }
                cv_.notify_all();
            }
        }
        return luma::core::Status::Ok();
    }

    luma::core::Status readSome(uint8_t* buf, std::size_t max_len, int timeout_ms,
                                std::size_t& out_read) override {
        out_read = 0;
        std::unique_lock<std::mutex> lock(mu_);
        if (!open_) {
            return luma::core::Status::Error(luma::core::ErrorCode::kNotConnected, "closed");
        }
        if (rx_.empty()) {
            cv_.wait_for(lock, std::chrono::milliseconds(timeout_ms > 0 ? timeout_ms : 1),
                         [&]() { return !open_ || !rx_.empty(); });
        }
        if (!open_) {
            return luma::core::Status::Error(luma::core::ErrorCode::kNotConnected, "closed");
        }
        if (rx_.empty()) {
            return luma::core::Status::Error(luma::core::ErrorCode::kTimeout, "timeout");
        }
        while (out_read < max_len && !rx_.empty()) {
            buf[out_read++] = rx_.front();
            rx_.pop_front();
        }
        return luma::core::Status::Ok();
    }

    int coordSetCount() const {
        std::lock_guard<std::mutex> lock(mu_);
        return coord_set_count_;
    }
    int singleServoCount() const {
        std::lock_guard<std::mutex> lock(mu_);
        return single_servo_count_;
    }
    int16_t currentId1Pulse() const {
        std::lock_guard<std::mutex> lock(mu_);
        return id1_pulse_;
    }
    luma::core::ArmPose currentPose() const {
        std::lock_guard<std::mutex> lock(mu_);
        return pose_;
    }

private:
    mutable std::mutex mu_;
    std::condition_variable cv_;
    bool open_ = false;
    bool torque_enabled_ = false;
    bool drop_first_single_servo_ = false;
    luma::core::ArmPose pose_{};
    int16_t id1_pulse_ = 2048;
    int16_t last_single_servo_pulse_ = 2048;
    int coord_set_count_ = 0;
    int single_servo_count_ = 0;
    luma::execution::proto::FrameParser parser_;
    std::deque<uint8_t> rx_;
    std::vector<uint8_t> seen_cmds_;
};

}  // namespace

LUMA_TEST(A01_AudioDaemonPublishesMappedDoaVoiceEventOverUds) {
    const std::string sock =
        "/tmp/luma_test_audio_doa_" + std::to_string(static_cast<long>(::getpid())) + ".sock";

    luma::core::UdsHubConfig hcfg{};
    hcfg.socket_path = sock;
    hcfg.hub_process_id = luma::core::ProcessId::kMotiond;
    hcfg.epoll_wait_ms = 20;
    luma::core::UdsHub hub(hcfg);

    std::mutex mu;
    std::condition_variable cv;
    std::vector<luma::core::AudioVoiceEventMsg> events;

    auto sub = hub.subscribeTyped<luma::core::AudioVoiceEventMsg>(
        luma::core::TopicId::kAudioVoiceEvent, [&](const luma::core::AudioVoiceEventMsg& ev) {
            {
                std::lock_guard<std::mutex> lock(mu);
                events.push_back(ev);
            }
            cv.notify_all();
        });
    LUMA_EXPECT_TRUE(hub.start().ok());

    auto mock_doa = std::make_shared<MockDoaSerialTransport>();
    luma::app::AudioDaemonConfig acfg{};
    acfg.socket_path = sock;
    acfg.mock_mode = true;
    acfg.heartbeat_interval_ms = 30;
    acfg.doa_transport_override = mock_doa;
    acfg.doa_cooldown_ms = 0;
    acfg.doa_enable_half_duplex_gate = false;
    acfg.doa_yaw_cfg.zero_offset_deg = 0.0f;
    acfg.doa_yaw_cfg.angle_sign = -1.0f;
    acfg.doa_yaw_cfg.min_yaw_deg = -115.0f;
    acfg.doa_yaw_cfg.max_yaw_deg = 28.0f;
    acfg.doa_yaw_cfg.reject_rear_margin_deg = 35.0f;

    luma::app::AudioDaemon audiod(acfg);
    LUMA_EXPECT_TRUE(audiod.start().ok());

    // 等待 UDS 连接建立
    std::this_thread::sleep_for(std::chrono::milliseconds(150));

    // 1. 合法开阔侧唤醒：raw=30° -> target_yaw=-30° (has_doa=1)
    mock_doa->pushRx(luma::perception::linggou::encodeJsonFrame(
        luma::perception::linggou::kWakeupEvent, 1U,
        R"({"content":{"info":"{\"ivw\":{\"beam\":0,\"physical\":0,\"score\":995.0,\"angle\":30.0,\"keyword\":\"你好露玛\"}}","result":"你好露玛"},"type":"aiui_event"})"));

    // 2. 墙后盲区唤醒：raw=240° -> rel=+120° > 28+35 -> 拒止转向但仍保留语音唤醒 (has_doa=0)
    mock_doa->pushRx(luma::perception::linggou::encodeJsonFrame(
        luma::perception::linggou::kWakeupEvent, 2U,
        R"({"content":{"info":"{\"ivw\":{\"beam\":4,\"physical\":4,\"score\":910.0,\"angle\":240.0,\"keyword\":\"你好露玛\"}}","result":"你好露玛"},"type":"aiui_event"})"));

    {
        std::unique_lock<std::mutex> lock(mu);
        LUMA_EXPECT_TRUE(cv.wait_for(lock, std::chrono::milliseconds(1500),
                                     [&]() { return events.size() >= 2U; }));
        LUMA_EXPECT_EQ(events.size(), std::size_t{2});

        LUMA_EXPECT_EQ(events[0].has_doa, uint8_t{1});
        LUMA_EXPECT_TRUE(std::fabs(events[0].doa_angle_deg - (-30.0f)) < 1e-2f);
        LUMA_EXPECT_EQ(std::string(events[0].keyword), std::string("你好露玛"));

        LUMA_EXPECT_EQ(events[1].has_doa, uint8_t{0});
        LUMA_EXPECT_EQ(static_cast<int>(events[1].kind),
                       static_cast<int>(luma::core::AudioVoiceKind::kWake));
    }

    const auto st = audiod.stats();
    LUMA_EXPECT_EQ(st.doa_events_received, uint64_t{2});
    LUMA_EXPECT_EQ(st.doa_events_rejected_rear, uint64_t{1});

    audiod.stop();
    hub.stop();
}

LUMA_TEST(A02_FullStackUdsAudioBrainMotionExecuteLookAtFoldbackAndRetry) {
    const std::string sock =
        "/tmp/luma_test_doa_fullstack_" + std::to_string(static_cast<long>(::getpid())) + ".sock";

    // 初始大悬臂位姿 R=310mm > 250mm，且注入首包 0x33 丢包，验证自动折返 + 0x0B 重试闭环
    auto mock_arm = std::make_shared<MockNexArmSerialTransport>(
        luma::core::ArmPose{310.0f, 0.0f, 240.0f, -40.0f, 0.0f, -30.0f}, 2048);
    mock_arm->setDropFirstSingleServo(true);

    luma::app::MotionDaemonConfig mcfg{};
    mcfg.socket_path = sock;
    mcfg.mock_mode = false;
    mcfg.execute = true;
    mcfg.arm_transport_override = mock_arm;
    mcfg.look_at_settle_ms = 0;  // 离线单测零等待加速
    mcfg.look_at_max_attempts = 2;
    mcfg.look_at_readback_timeout_ms = 500;
    luma::app::MotionDaemon motiond(mcfg);
    LUMA_EXPECT_TRUE(motiond.start().ok());

    luma::app::BrainDaemonConfig bcfg{};
    bcfg.socket_path = sock;
    bcfg.global_shm_name.clear();
    bcfg.wrist_shm_name.clear();
    bcfg.heartbeat_interval_ms = 50;
    bcfg.tick_interval_ms = 25;
    luma::app::BrainDaemon braind(bcfg);
    LUMA_EXPECT_TRUE(braind.start().ok());

    auto mock_doa = std::make_shared<MockDoaSerialTransport>();
    luma::app::AudioDaemonConfig acfg{};
    acfg.socket_path = sock;
    acfg.mock_mode = true;
    acfg.heartbeat_interval_ms = 50;
    acfg.doa_transport_override = mock_doa;
    acfg.doa_cooldown_ms = 0;
    acfg.doa_enable_half_duplex_gate = false;
    acfg.doa_yaw_cfg.zero_offset_deg = 0.0f;
    acfg.doa_yaw_cfg.angle_sign = -1.0f;
    acfg.doa_yaw_cfg.min_yaw_deg = -115.0f;
    acfg.doa_yaw_cfg.max_yaw_deg = 28.0f;
    acfg.doa_yaw_cfg.reject_rear_margin_deg = 35.0f;
    luma::app::AudioDaemon audiod(acfg);
    LUMA_EXPECT_TRUE(audiod.start().ok());

    // 观察者监听 kMotionCmdAck 验证端到端完成与拦墙拒止
    luma::core::UdsClientConfig ocfg{};
    ocfg.socket_path = sock;
    ocfg.process_id = luma::core::ProcessId::kUnknown;
    luma::core::UdsClientBus obs(ocfg);
    std::mutex ack_mu;
    std::condition_variable ack_cv;
    std::vector<luma::core::SkillCmdAckMsg> acks;
    auto ack_sub = obs.subscribeTyped<luma::core::SkillCmdAckMsg>(
        luma::core::TopicId::kMotionCmdAck, [&](const luma::core::SkillCmdAckMsg& ack) {
            {
                std::lock_guard<std::mutex> lock(ack_mu);
                acks.push_back(ack);
            }
            ack_cv.notify_all();
        });
    LUMA_EXPECT_TRUE(obs.start().ok());
    LUMA_EXPECT_TRUE(obs.waitConnected(2000));

    // 等待 braind + audiod 建连与清晰锁存握手完成
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    // 1. 左侧开阔方向唤醒 raw=45° -> target=-45° (pulse=1536)：触发低力矩折返 + 0x33 首包重试到位
    mock_doa->pushRx(luma::perception::linggou::encodeJsonFrame(
        luma::perception::linggou::kWakeupEvent, 10U,
        R"({"content":{"info":"{\"ivw\":{\"beam\":1,\"physical\":1,\"score\":980.0,\"angle\":45.0,\"keyword\":\"你好露玛\"}}","result":"你好露玛"},"type":"aiui_event"})"));

    {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(3000);
        while (std::chrono::steady_clock::now() < deadline &&
               motiond.motionStats().look_at_readback_ok < 1U) {
            std::this_thread::sleep_for(std::chrono::milliseconds(15));
        }
    }

    const auto ms1 = motiond.motionStats();
    LUMA_EXPECT_EQ(ms1.look_at_cmds, uint64_t{1});
    LUMA_EXPECT_EQ(ms1.look_at_foldbacks, uint64_t{1});
    LUMA_EXPECT_EQ(ms1.look_at_retries, uint64_t{1});
    LUMA_EXPECT_EQ(ms1.look_at_readback_ok, uint64_t{1});
    LUMA_EXPECT_EQ(ms1.look_at_readback_fail, uint64_t{0});
    LUMA_EXPECT_EQ(mock_arm->coordSetCount(), 1);
    LUMA_EXPECT_EQ(mock_arm->singleServoCount(), 2);
    const int16_t expected_p45 = luma::algo::DoaYawMapper::yawDegToPulse(-45.0f);
    LUMA_EXPECT_EQ(mock_arm->currentId1Pulse(), expected_p45);
    const auto folded_pose = mock_arm->currentPose();
    LUMA_EXPECT_TRUE(std::hypot(folded_pose.x_mm, folded_pose.y_mm) <= 250.5f);

    // 2. 临近墙侧唤醒 raw=320° (+40°) -> 被 AudioDaemon 钳位到 +28° (2366)，安全到位
    mock_doa->pushRx(luma::perception::linggou::encodeJsonFrame(
        luma::perception::linggou::kWakeupEvent, 11U,
        R"({"content":{"info":"{\"ivw\":{\"beam\":5,\"physical\":5,\"score\":950.0,\"angle\":320.0,\"keyword\":\"你好露玛\"}}","result":"你好露玛"},"type":"aiui_event"})"));
    {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(3000);
        while (std::chrono::steady_clock::now() < deadline &&
               motiond.motionStats().look_at_readback_ok < 2U) {
            std::this_thread::sleep_for(std::chrono::milliseconds(15));
        }
    }
    LUMA_EXPECT_EQ(motiond.motionStats().look_at_readback_ok, uint64_t{2});
    LUMA_EXPECT_EQ(mock_arm->currentId1Pulse(), int16_t{2366});

    // 3. 直接向 motiond 注入非法越界指令 kLookAtYaw(+32°) -> SafetyGuard 强拦且 0 新写帧
    const int prev_single_cnt = mock_arm->singleServoCount();
    luma::core::SkillCmdMsg bad_cmd{};
    bad_cmd.cmd_seq = 7777;
    bad_cmd.issued_ms = luma::core::steadyNowMs();
    bad_cmd.ttl_ms = 2000;
    bad_cmd.action = luma::core::SkillAction::kLookAtYaw;
    bad_cmd.target_yaw_deg = 32.0f;
    bad_cmd.duration_ms = 800;
    LUMA_EXPECT_TRUE(obs.publishTyped(luma::core::TopicId::kMotionSkillCmd, bad_cmd).ok());

    bool got_wall_reject = false;
    {
        std::unique_lock<std::mutex> lock(ack_mu);
        got_wall_reject = ack_cv.wait_for(lock, std::chrono::milliseconds(2000), [&]() {
            for (const auto& a : acks) {
                if (a.cmd_seq == 7777 && a.state == luma::core::CmdAckState::kRejected &&
                    a.safety_code == luma::core::SafetyViolationCode::kBaseYawLimit) {
                    return true;
                }
            }
            return false;
        });
    }
    LUMA_EXPECT_TRUE(got_wall_reject);
    LUMA_EXPECT_EQ(mock_arm->singleServoCount(), prev_single_cnt);

    ack_sub.reset();
    obs.stop();
    audiod.stop();
    braind.stop();
    motiond.stop();
}

LUMA_TEST_MAIN()
