#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include "luma/core/types.hpp"
#include "luma/hal/transport.hpp"
#include "luma/perception/linggou_doa_protocol.hpp"

namespace luma::perception {

struct LinggouDoaSourceConfig {
    linggou::ParserConfig parser_cfg{};
    int read_timeout_ms = 50;
    float min_score = 0.0f;            // 过滤低于该置信分的唤醒（<= 0 不过滤）
    int64_t cooldown_ms = 800;         // 连续重复唤醒冷却防抖（基于 steady_clock）
    bool auto_handshake_ack = true;    // 收到 0x01 握手帧自动回 0xFF ACK
};

struct LinggouDoaStats {
    uint64_t frames_parsed = 0;
    uint64_t handshake_acks_sent = 0;
    uint64_t wakeup_events = 0;
    uint64_t wakeup_filtered_score = 0;
    uint64_t wakeup_filtered_cooldown = 0;
    uint64_t wakeup_filtered_gate = 0;
    uint64_t wakeup_parse_errors = 0;
    uint64_t checksum_errors = 0;
    uint64_t noise_bytes_skipped = 0;
    uint64_t io_errors = 0;
    bool has_last_event = false;
    linggou::WakeupEvent last_event{};
};

// ============================================================================
// LinggouDoaSource：聆构 R1 六麦 DOA 串口异步采集器（依赖 hal::ITransport）
//
// 职责：
//   - 独立线程持续轮询串口，送入 LinggouFrameParser 抗 R329 内核日志解析；
//   - 自动回发 0xFF 握手确认；
//   - 对 0x04 唤醒事件做分数/冷却/可选半双工门控过滤后在锁外触发回调（CS-002）；
//   - 支持同步双向控制指令：requestFirmwareVersion()、setWakeupKeyword()、setBeam()。
// ============================================================================
class LinggouDoaSource final {
public:
    using WakeupCallback = std::function<void(const linggou::WakeupEvent&)>;
    using MuteGateFn = std::function<bool(core::SteadyMs)>;
    using ClockFn = std::function<core::SteadyMs()>;

    LinggouDoaSource(std::shared_ptr<hal::ITransport> transport,
                     LinggouDoaSourceConfig cfg = {},
                     ClockFn clock_fn = {});
    ~LinggouDoaSource();

    LinggouDoaSource(const LinggouDoaSource&) = delete;
    LinggouDoaSource& operator=(const LinggouDoaSource&) = delete;

    // 作用：注入可选半双工防自激门控（需在 start() 前调用；自唤醒调试时不设置即可）。
    core::Status setMuteGate(MuteGateFn gate_fn);

    // 作用：打开底层串口并启动后台解析线程。
    core::Status start(WakeupCallback cb);

    // 作用：安全停止后台线程并关闭底层传输（幂等）。
    void stop() noexcept;

    bool isRunning() const noexcept { return running_.load(std::memory_order_acquire); }

    // 作用：查询固件版本（0x05 {"type":"version"}），等待匹配 msg_id 的 0x05 应答。
    core::Status requestFirmwareVersion(std::string& out_version, int timeout_ms = 2000);

    // 作用：写入自定义中文唤醒词（如 "你好露玛"，threshold 必须在 [500, 1500] 内，强制字符串编码）。
    // 注意：硬件写入成功返回 code=0 后，需断电重启麦克风阵列方可生效（掉电保留）。
    core::Status setWakeupKeyword(const std::string& keyword,
                                  int threshold,
                                  std::string& out_ack_content,
                                  int timeout_ms = 2500);

    // 作用：设置定向波束并触发手动唤醒（beam ∈ [0, 5]）。
    core::Status setBeam(int beam, std::string& out_ack_content, int timeout_ms = 2000);

    LinggouDoaStats stats() const;

private:
    core::SteadyMs nowMs() const;
    uint16_t nextMsgId() noexcept;
    core::Status writeFrameLocked(const std::vector<uint8_t>& frame);
    core::Status sendUserCmdAndWaitAck(uint16_t msg_id,
                                       const std::vector<uint8_t>& frame,
                                       linggou::UserAck& out_ack,
                                       int timeout_ms);
    void readLoop();

    std::shared_ptr<hal::ITransport> transport_;
    LinggouDoaSourceConfig cfg_{};
    ClockFn clock_fn_{};

    mutable std::mutex cb_mu_;
    WakeupCallback cb_;
    MuteGateFn mute_gate_;

    std::mutex tx_mu_;
    std::atomic<uint16_t> msg_id_seq_{1};

    std::mutex ack_mu_;
    std::condition_variable ack_cv_;
    bool waiting_ack_ = false;
    uint16_t waiting_ack_id_ = 0;
    std::optional<linggou::UserAck> received_ack_;

    std::thread reader_thread_;
    std::atomic<bool> running_{false};
    std::atomic<bool> stop_requested_{false};

    mutable std::mutex stats_mu_;
    LinggouDoaStats stats_{};
};

}  // namespace luma::perception
