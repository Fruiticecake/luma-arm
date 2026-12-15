#include "test_framework.hpp"

#include "luma/app/daemon_nodes.hpp"
#include "luma/core/types.hpp"
#include "luma/core/uds_message_bus.hpp"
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

LUMA_TEST_MAIN()
