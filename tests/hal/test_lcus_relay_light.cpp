#include "test_framework.hpp"
#include "luma/hal/lcus_relay_light.hpp"
#include "luma/hal/posix_serial_transport.hpp"

#include <cstdint>
#include <memory>
#include <vector>

namespace {

class MockTransport final : public luma::hal::ITransport {
public:
    luma::core::Status open() override {
        open_ = true;
        return luma::core::Status::Ok();
    }

    void close() override { open_ = false; }

    bool isOpen() const override { return open_; }

    luma::core::Status writeAll(const uint8_t* data, std::size_t len) override {
        if (!open_) {
            return luma::core::Status::Error(luma::core::ErrorCode::kNotConnected, "closed");
        }
        writes.emplace_back(data, data + len);
        return luma::core::Status::Ok();
    }

    luma::core::Status readSome(uint8_t*, std::size_t, int, std::size_t& out_read) override {
        out_read = 0;
        return luma::core::Status::Ok();
    }

    bool open_ = true;
    std::vector<std::vector<uint8_t>> writes;
};

}  // namespace

LUMA_TEST(H01_LcusRelayOnOffAndDedup) {
    auto transport = std::make_shared<MockTransport>();
    luma::hal::LcusRelayLight relay(transport);

    LUMA_EXPECT_FALSE(relay.hasState());
    LUMA_EXPECT_FALSE(relay.isOn());

    LUMA_EXPECT_TRUE(relay.setPercent(75).ok());
    LUMA_EXPECT_TRUE(relay.hasState());
    LUMA_EXPECT_TRUE(relay.isOn());
    LUMA_EXPECT_EQ(transport->writes.size(), std::size_t{1});
    const std::vector<uint8_t> expect_on{0xA0, 0x01, 0x01, 0xA2};
    LUMA_EXPECT_TRUE(transport->writes[0] == expect_on);

    // 重复亮灯（从 75% 变 80%）不重复发送串口开关包
    LUMA_EXPECT_TRUE(relay.setPercent(80).ok());
    LUMA_EXPECT_EQ(transport->writes.size(), std::size_t{1});

    LUMA_EXPECT_TRUE(relay.setPercent(0).ok());
    LUMA_EXPECT_FALSE(relay.isOn());
    LUMA_EXPECT_EQ(transport->writes.size(), std::size_t{2});
    const std::vector<uint8_t> expect_off{0xA0, 0x01, 0x00, 0xA1};
    LUMA_EXPECT_TRUE(transport->writes[1] == expect_off);

    // force=true 强制重发
    LUMA_EXPECT_TRUE(relay.setPercent(0, true).ok());
    LUMA_EXPECT_EQ(transport->writes.size(), std::size_t{3});
    LUMA_EXPECT_TRUE(transport->writes[2] == expect_off);
}

LUMA_TEST(H02_LcusRelayClosedTransportError) {
    auto transport = std::make_shared<MockTransport>();
    transport->close();
    luma::hal::LcusRelayLight relay(transport);

    const auto st = relay.setOn(true);
    LUMA_EXPECT_FALSE(st.ok());
    LUMA_EXPECT_EQ(static_cast<int>(st.code),
                   static_cast<int>(luma::core::ErrorCode::kNotConnected));
}

LUMA_TEST(H03_PosixSerialAcceptsStandardBaudrates) {
    for (uint32_t baud : {9600U, 19200U, 38400U, 57600U, 115200U, 1000000U}) {
        luma::hal::PosixSerialTransport serial("/dev/luma_nonexistent_tty_for_test", baud);
        const auto st = serial.open();
        LUMA_EXPECT_FALSE(st.ok());
        // 波特率应通过校验，在 open() 阶段返回 kIoError 而非 kInvalidArg
        LUMA_EXPECT_EQ(static_cast<int>(st.code),
                       static_cast<int>(luma::core::ErrorCode::kIoError));
    }

    luma::hal::PosixSerialTransport bad_serial("/dev/luma_nonexistent_tty_for_test", 12345U);
    const auto bad_st = bad_serial.open();
    LUMA_EXPECT_FALSE(bad_st.ok());
    LUMA_EXPECT_EQ(static_cast<int>(bad_st.code),
                   static_cast<int>(luma::core::ErrorCode::kInvalidArg));
}

LUMA_TEST_MAIN()
