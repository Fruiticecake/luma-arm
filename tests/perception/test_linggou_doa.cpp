#include "test_framework.hpp"

#include "luma/hal/transport.hpp"
#include "luma/perception/linggou_doa_protocol.hpp"
#include "luma/perception/linggou_doa_source.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace {

using namespace luma::perception;

class PipeMockTransport final : public luma::hal::ITransport {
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
        tx_cv_.notify_all();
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

    void pushRxAscii(const std::string& text) {
        std::vector<uint8_t> bytes(text.begin(), text.end());
        pushRx(bytes);
    }

    bool waitForWriteCount(std::size_t expected, int timeout_ms) {
        std::unique_lock<std::mutex> lock(mu_);
        return tx_cv_.wait_for(lock, std::chrono::milliseconds(timeout_ms),
                               [&]() { return writes_.size() >= expected; });
    }

    std::vector<std::vector<uint8_t>> writesSnapshot() const {
        std::lock_guard<std::mutex> lock(mu_);
        return writes_;
    }

private:
    mutable std::mutex mu_;
    std::condition_variable cv_;
    std::condition_variable tx_cv_;
    bool open_ = false;
    std::deque<uint8_t> rx_;
    std::vector<std::vector<uint8_t>> writes_;
};

}  // namespace

LUMA_TEST(D01_ChecksumAndFrameEncodeDecode) {
    // 校验厂商示例握手帧：A5 01 01 04 00 01 00 A5 00 00 00 [checksum]
    const uint8_t handshake_payload[4] = {0xA5, 0x00, 0x00, 0x00};
    const auto frame = linggou::encodeFrame(linggou::kHandshake, 1U, handshake_payload, 4U);
    LUMA_EXPECT_EQ(frame.size(), std::size_t{12});
    LUMA_EXPECT_EQ(frame[0], uint8_t{0xA5});
    LUMA_EXPECT_EQ(frame[1], uint8_t{0x01});
    LUMA_EXPECT_EQ(frame[2], uint8_t{0x01});
    LUMA_EXPECT_EQ(frame[3], uint8_t{0x04});
    LUMA_EXPECT_EQ(frame[4], uint8_t{0x00});
    LUMA_EXPECT_EQ(frame[5], uint8_t{0x01});
    LUMA_EXPECT_EQ(frame[6], uint8_t{0x00});

    uint32_t sum = 0;
    for (uint8_t b : frame) {
        sum += b;
    }
    LUMA_EXPECT_EQ(sum & 0xFFU, uint32_t{0});

    const auto ack = linggou::encodeHandshakeAck(0x1234U);
    LUMA_EXPECT_EQ(ack.size(), std::size_t{12});
    LUMA_EXPECT_EQ(ack[2], uint8_t{0xFF});
    LUMA_EXPECT_EQ(ack[5], uint8_t{0x34});
    LUMA_EXPECT_EQ(ack[6], uint8_t{0x12});
}

LUMA_TEST(D02_ParserSurvivesR329KernelLogsAndFalseSync) {
    linggou::FrameParser parser;
    std::vector<linggou::Frame> frames;

    const std::string real_json =
        R"({"content":{"info":"{\"ivw\":{\"beam\":0,\"physical\":0,\"score\":992.0,\"angle\":18.0,\"keyword\":\"你好露玛\"}}","result":"你好露玛"},"type":"aiui_event"})";
    const auto real_frame = linggou::encodeJsonFrame(linggou::kWakeupEvent, 42U, real_json);

    // 构造强污染字节流：R329 内核 ASCII 日志 + 伪造 0xA5 0x01 + 坏校验帧紧贴真实帧 + 尾部日志
    std::vector<uint8_t> stream;
    const std::string log1 = "[123.456] handle_ep0: usb gadget ep0 req\r\n";
    stream.insert(stream.end(), log1.begin(), log1.end());

    // 伪造的 0xA5 0x01 同步头（后面紧跟真实帧，若吞包会丢失真实帧）
    stream.push_back(0xA5);
    stream.push_back(0x01);
    stream.push_back(0x04);
    stream.push_back(0x20);
    stream.push_back(0x00);
    stream.push_back(0x09);
    stream.push_back(0x00);
    stream.push_back('X');  // 首字节不是 '{'，应立即 1 字节滑动

    // 校验和故意破坏的 0x01 帧
    auto bad_hs = linggou::encodeHandshakeAck(7U);
    bad_hs.back() ^= 0x01U;
    stream.insert(stream.end(), bad_hs.begin(), bad_hs.end());

    // 真实唤醒帧
    stream.insert(stream.end(), real_frame.begin(), real_frame.end());

    // 尾部 ASCII 日志
    const std::string log2 = "handle_ep0 done\n";
    stream.insert(stream.end(), log2.begin(), log2.end());

    // 逐字节喂入模拟串口最严苛碎片到达
    for (uint8_t b : stream) {
        (void)parser.feed(&b, 1U, frames, 1000);
    }

    LUMA_EXPECT_EQ(frames.size(), std::size_t{1});
    LUMA_EXPECT_EQ(frames[0].msg_type, uint8_t{linggou::kWakeupEvent});
    LUMA_EXPECT_EQ(frames[0].msg_id, uint16_t{42});
    LUMA_EXPECT_TRUE(parser.stats().noise_bytes_skipped >= log1.size());
    LUMA_EXPECT_TRUE(parser.stats().checksum_errors >= 1U);

    const std::string decoded(reinterpret_cast<const char*>(frames[0].payload.data()),
                              frames[0].payload.size());
    linggou::WakeupEvent ev{};
    LUMA_EXPECT_TRUE(linggou::parseWakeupEventJson(decoded, ev).ok());
    LUMA_EXPECT_TRUE(std::fabs(ev.angle_deg - 18.0f) < 1e-3f);
    LUMA_EXPECT_EQ(ev.beam, 0);
    LUMA_EXPECT_EQ(ev.physical, 0);
    LUMA_EXPECT_TRUE(ev.has_score);
    LUMA_EXPECT_TRUE(std::fabs(ev.score - 992.0f) < 1e-2f);
    LUMA_EXPECT_EQ(ev.keyword, std::string("你好露玛"));
    LUMA_EXPECT_EQ(ev.event_type, std::string("aiui_event"));
}

LUMA_TEST(D03_ParserStaleCandidateSlideRecovery) {
    linggou::ParserConfig pcfg{};
    pcfg.stale_frame_timeout_ms = 100;
    linggou::FrameParser parser(pcfg);
    std::vector<linggou::Frame> frames;

    // 伪造合法前缀（长度为 100 字节的 0x04 JSON，但永远收不全）
    const uint8_t stalled[10] = {0xA5, 0x01, 0x04, 100, 0x00, 0x01, 0x00, '{', '"', 'a'};
    (void)parser.feed(stalled, sizeof(stalled), frames, 1000);
    LUMA_EXPECT_EQ(frames.size(), std::size_t{0});

    // 紧接着到来一条真实短唤醒帧（总长 30 字节 < 108 字节），若无超时滑动会被卡死
    const auto real_frame = linggou::encodeJsonFrame(
        linggou::kWakeupEvent, 9U, R"({"type":"aiui_event","content":{"beam":2,"angle":120}})");
    (void)parser.feed(real_frame.data(), real_frame.size(), frames, 1050);
    LUMA_EXPECT_EQ(frames.size(), std::size_t{0});

    // 超过 stale_frame_timeout_ms 后推进，应滑出伪头并成功恢复内嵌真实帧
    (void)parser.flushStale(1200, frames);
    LUMA_EXPECT_EQ(frames.size(), std::size_t{1});
    LUMA_EXPECT_EQ(frames[0].msg_id, uint16_t{9});
    LUMA_EXPECT_TRUE(parser.stats().stale_frame_resyncs >= 1U);
}

LUMA_TEST(D04_ParseAllThreeVendorJsonLayouts) {
    // 1. 实机双层转义 JSON（你好小亚 / 你好露玛）
    {
        linggou::WakeupEvent ev{};
        const std::string s =
            R"({"content":{"info":"{\"ivw\":{\"beam\":3,\"physical\":3,\"score\":1105.5,\"angle\":242.0,\"keyword\":\"你好露玛\"}}","result":"你好露玛"},"type":"aiui_event"})";
        LUMA_EXPECT_TRUE(linggou::parseWakeupEventJson(s, ev).ok());
        LUMA_EXPECT_TRUE(std::fabs(ev.angle_deg - 242.0f) < 1e-3f);
        LUMA_EXPECT_EQ(ev.beam, 3);
        LUMA_EXPECT_EQ(ev.keyword, std::string("你好露玛"));
    }
    // 2. 直接在 content 层的 JSON（串口协议.pdf 示例，confidence 字段）
    {
        linggou::WakeupEvent ev{};
        const std::string s =
            R"({"type":"aiui_event","content":{"beam":1,"angle":45,"confidence":950}})";
        LUMA_EXPECT_TRUE(linggou::parseWakeupEventJson(s, ev).ok());
        LUMA_EXPECT_TRUE(std::fabs(ev.angle_deg - 45.0f) < 1e-3f);
        LUMA_EXPECT_EQ(ev.beam, 1);
        LUMA_EXPECT_TRUE(ev.has_score);
        LUMA_EXPECT_TRUE(std::fabs(ev.score - 950.0f) < 1e-2f);
    }
    // 3. 根层 JSON
    {
        linggou::WakeupEvent ev{};
        const std::string s = R"({"angle":359.5,"physical":0,"keyword":"你好露玛"})";
        LUMA_EXPECT_TRUE(linggou::parseWakeupEventJson(s, ev).ok());
        LUMA_EXPECT_TRUE(std::fabs(ev.angle_deg - 359.5f) < 1e-3f);
        LUMA_EXPECT_EQ(ev.beam, 0);
        LUMA_EXPECT_EQ(ev.keyword, std::string("你好露玛"));
    }
}

LUMA_TEST(D05_SetWakeupKeywordEnforcesStringThresholdAndBounds) {
    std::vector<uint8_t> frame;
    LUMA_EXPECT_FALSE(linggou::encodeSetWakeupKeyword(1U, "", 700, frame).ok());
    LUMA_EXPECT_FALSE(linggou::encodeSetWakeupKeyword(1U, "你好露玛", 499, frame).ok());
    LUMA_EXPECT_FALSE(linggou::encodeSetWakeupKeyword(1U, "你好露玛", 1501, frame).ok());

    LUMA_EXPECT_TRUE(linggou::encodeSetWakeupKeyword(5U, "你好露玛", 700, frame).ok());
    LUMA_EXPECT_TRUE(frame.size() > linggou::kHeaderSize + 1U);
    const std::string json(reinterpret_cast<const char*>(frame.data() + linggou::kHeaderSize),
                           frame.size() - linggou::kHeaderSize - 1U);
    // 必须包含带双引号的字符串阈值 "threshold":"700"
    LUMA_EXPECT_TRUE(json.find(R"("threshold":"700")") != std::string::npos);
    LUMA_EXPECT_TRUE(json.find(R"("keyword":"你好露玛")") != std::string::npos);
}

LUMA_TEST(D06_AsyncSourceAutoHandshakeFilterAndCmdAck) {
    auto transport = std::make_shared<PipeMockTransport>();
    LinggouDoaSourceConfig cfg{};
    cfg.read_timeout_ms = 10;
    cfg.min_score = 600.0f;
    cfg.cooldown_ms = 500;
    cfg.auto_handshake_ack = true;

    std::atomic<luma::core::SteadyMs> fake_clock{1000};
    LinggouDoaSource src(transport, cfg, [&]() { return fake_clock.load(); });

    std::atomic<bool> gate_muted{false};
    LUMA_EXPECT_TRUE(src.setMuteGate([&](luma::core::SteadyMs) {
        return gate_muted.load();
    }).ok());

    std::mutex mu;
    std::condition_variable cv;
    std::vector<linggou::WakeupEvent> received;

    LUMA_EXPECT_TRUE(src.start([&](const linggou::WakeupEvent& ev) {
        {
            std::lock_guard<std::mutex> lock(mu);
            received.push_back(ev);
        }
        cv.notify_all();
    }).ok());

    // 1. 收到 0x01 握手帧（msg_id=17），应自动回发同 ID 的 0xFF 握手确认
    const uint8_t hs_payload[4] = {0xA5, 0x00, 0x00, 0x00};
    transport->pushRxAscii("handle_ep0 boot\n");
    transport->pushRx(linggou::encodeFrame(linggou::kHandshake, 17U, hs_payload, 4U));
    LUMA_EXPECT_TRUE(transport->waitForWriteCount(1U, 1000));
    const auto writes1 = transport->writesSnapshot();
    LUMA_EXPECT_TRUE(writes1[0] == linggou::encodeHandshakeAck(17U));

    // 2. 低分唤醒被过滤，门控开启时被过滤，正常唤醒通过
    transport->pushRx(linggou::encodeJsonFrame(
        linggou::kWakeupEvent, 20U,
        R"({"type":"aiui_event","content":{"info":"{\"ivw\":{\"beam\":0,\"angle\":10.0,\"score\":400.0,\"keyword\":\"你好露玛\"}}"}})"));
    gate_muted.store(true);
    transport->pushRx(linggou::encodeJsonFrame(
        linggou::kWakeupEvent, 21U,
        R"({"type":"aiui_event","content":{"info":"{\"ivw\":{\"beam\":0,\"angle\":20.0,\"score\":900.0,\"keyword\":\"你好露玛\"}}"}})"));
    std::this_thread::sleep_for(std::chrono::milliseconds(40));
    gate_muted.store(false);

    transport->pushRx(linggou::encodeJsonFrame(
        linggou::kWakeupEvent, 22U,
        R"({"type":"aiui_event","content":{"info":"{\"ivw\":{\"beam\":1,\"angle\":35.0,\"score\":980.0,\"keyword\":\"你好露玛\"}}"}})"));

    {
        std::unique_lock<std::mutex> lock(mu);
        LUMA_EXPECT_TRUE(cv.wait_for(lock, std::chrono::milliseconds(1000),
                                     [&]() { return received.size() >= 1U; }));
        LUMA_EXPECT_EQ(received.size(), std::size_t{1});
        LUMA_EXPECT_TRUE(std::fabs(received[0].angle_deg - 35.0f) < 1e-3f);
        LUMA_EXPECT_EQ(received[0].keyword, std::string("你好露玛"));
    }

    // 3. 测试同步命令 setWakeupKeyword 与 0x05 ACK 匹配
    std::thread responder([&]() {
        if (transport->waitForWriteCount(2U, 1000)) {
            const auto ws = transport->writesSnapshot();
            const uint16_t cmd_id = static_cast<uint16_t>(
                static_cast<uint16_t>(ws[1][5]) |
                static_cast<uint16_t>(static_cast<uint16_t>(ws[1][6]) << 8U));
            transport->pushRx(linggou::encodeJsonFrame(
                linggou::kUserData, cmd_id, R"({"code":0,"content":"success"})"));
        }
    });
    std::string ack_str;
    LUMA_EXPECT_TRUE(src.setWakeupKeyword("你好露玛", 700, ack_str, 1500).ok());
    LUMA_EXPECT_EQ(ack_str, std::string("success"));
    responder.join();

    const auto st = src.stats();
    LUMA_EXPECT_EQ(st.handshake_acks_sent, uint64_t{1});
    LUMA_EXPECT_EQ(st.wakeup_events, uint64_t{1});
    LUMA_EXPECT_EQ(st.wakeup_filtered_score, uint64_t{1});
    LUMA_EXPECT_EQ(st.wakeup_filtered_gate, uint64_t{1});

    src.stop();
}

LUMA_TEST_MAIN()
