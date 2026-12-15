#include "luma/perception/linggou_doa_source.hpp"

#include <chrono>
#include <utility>
#include <vector>

namespace luma::perception {

LinggouDoaSource::LinggouDoaSource(std::shared_ptr<hal::ITransport> transport,
                                   LinggouDoaSourceConfig cfg,
                                   ClockFn clock_fn)
    : transport_(std::move(transport)),
      cfg_(cfg),
      clock_fn_(std::move(clock_fn)) {}

LinggouDoaSource::~LinggouDoaSource() {
    stop();
}

core::SteadyMs LinggouDoaSource::nowMs() const {
    return clock_fn_ ? clock_fn_() : core::steadyNowMs();
}

uint16_t LinggouDoaSource::nextMsgId() noexcept {
    return msg_id_seq_.fetch_add(1U, std::memory_order_relaxed);
}

core::Status LinggouDoaSource::setMuteGate(MuteGateFn gate_fn) {
    if (running_.load(std::memory_order_acquire)) {
        return core::Status::Error(core::ErrorCode::kBusy,
                                   "cannot change mute gate while LinggouDoaSource is running");
    }
    std::lock_guard<std::mutex> lock(cb_mu_);
    mute_gate_ = std::move(gate_fn);
    return core::Status::Ok();
}

core::Status LinggouDoaSource::start(WakeupCallback cb) {
    if (transport_ == nullptr) {
        return core::Status::Error(core::ErrorCode::kInvalidArg, "DOA transport is null");
    }
    if (running_.load(std::memory_order_acquire)) {
        return core::Status::Ok();
    }

    const core::Status open_st = transport_->open();
    if (!open_st.ok()) {
        return open_st;
    }

    {
        std::lock_guard<std::mutex> lock(cb_mu_);
        cb_ = std::move(cb);
    }
    {
        std::lock_guard<std::mutex> lock(stats_mu_);
        stats_ = LinggouDoaStats{};
    }

    stop_requested_.store(false, std::memory_order_release);
    running_.store(true, std::memory_order_release);
    reader_thread_ = std::thread(&LinggouDoaSource::readLoop, this);
    return core::Status::Ok();
}

void LinggouDoaSource::stop() noexcept {
    if (!running_.load(std::memory_order_acquire) && !reader_thread_.joinable()) {
        return;
    }

    stop_requested_.store(true, std::memory_order_release);
    {
        std::lock_guard<std::mutex> lock(ack_mu_);
        waiting_ack_ = false;
    }
    ack_cv_.notify_all();

    if (reader_thread_.joinable()) {
        reader_thread_.join();
    }
    if (transport_ != nullptr && transport_->isOpen()) {
        transport_->close();
    }
    running_.store(false, std::memory_order_release);
}

core::Status LinggouDoaSource::writeFrameLocked(const std::vector<uint8_t>& frame) {
    if (frame.empty()) {
        return core::Status::Error(core::ErrorCode::kInvalidArg, "Empty R1 frame");
    }
    std::lock_guard<std::mutex> lock(tx_mu_);
    if (transport_ == nullptr || !transport_->isOpen()) {
        return core::Status::Error(core::ErrorCode::kNotConnected, "DOA transport not open");
    }
    return transport_->writeAll(frame.data(), frame.size());
}

core::Status LinggouDoaSource::sendUserCmdAndWaitAck(uint16_t msg_id,
                                                     const std::vector<uint8_t>& frame,
                                                     linggou::UserAck& out_ack,
                                                     int timeout_ms) {
    if (!running_.load(std::memory_order_acquire)) {
        return core::Status::Error(core::ErrorCode::kNotConnected,
                                   "LinggouDoaSource is not running");
    }

    {
        std::lock_guard<std::mutex> lock(ack_mu_);
        waiting_ack_ = true;
        waiting_ack_id_ = msg_id;
        received_ack_.reset();
    }

    const core::Status wr_st = writeFrameLocked(frame);
    if (!wr_st.ok()) {
        std::lock_guard<std::mutex> lock(ack_mu_);
        waiting_ack_ = false;
        return wr_st;
    }

    std::unique_lock<std::mutex> lock(ack_mu_);
    const bool got = ack_cv_.wait_for(
        lock, std::chrono::milliseconds(timeout_ms > 0 ? timeout_ms : 1), [&]() {
            return stop_requested_.load(std::memory_order_acquire) || received_ack_.has_value();
        });
    waiting_ack_ = false;
    if (!got || !received_ack_.has_value()) {
        return core::Status::Error(core::ErrorCode::kTimeout,
                                   "Timed out waiting for R1 0x05 ack");
    }
    out_ack = *received_ack_;
    received_ack_.reset();
    if (out_ack.code != 0) {
        return core::Status::Error(core::ErrorCode::kProtocolError,
                                   "R1 command rejected (code=" + std::to_string(out_ack.code) +
                                       "): " + out_ack.content);
    }
    return core::Status::Ok();
}

core::Status LinggouDoaSource::requestFirmwareVersion(std::string& out_version, int timeout_ms) {
    const uint16_t id = nextMsgId();
    const auto frame = linggou::encodeGetVersion(id);
    linggou::UserAck ack{};
    const auto st = sendUserCmdAndWaitAck(id, frame, ack, timeout_ms);
    if (!st.ok()) {
        return st;
    }
    out_version = ack.content;
    return core::Status::Ok();
}

core::Status LinggouDoaSource::setWakeupKeyword(const std::string& keyword,
                                                int threshold,
                                                std::string& out_ack_content,
                                                int timeout_ms) {
    const uint16_t id = nextMsgId();
    std::vector<uint8_t> frame;
    if (auto enc_st = linggou::encodeSetWakeupKeyword(id, keyword, threshold, frame); !enc_st.ok()) {
        return enc_st;
    }
    linggou::UserAck ack{};
    const auto st = sendUserCmdAndWaitAck(id, frame, ack, timeout_ms);
    if (!st.ok()) {
        return st;
    }
    out_ack_content = ack.content;
    return core::Status::Ok();
}

core::Status LinggouDoaSource::setBeam(int beam, std::string& out_ack_content, int timeout_ms) {
    const uint16_t id = nextMsgId();
    const auto frame = linggou::encodeSetBeam(id, beam);
    if (frame.empty()) {
        return core::Status::Error(core::ErrorCode::kInvalidArg, "Beam must be in [0, 5]");
    }
    linggou::UserAck ack{};
    const auto st = sendUserCmdAndWaitAck(id, frame, ack, timeout_ms);
    if (!st.ok()) {
        return st;
    }
    out_ack_content = ack.content;
    return core::Status::Ok();
}

LinggouDoaStats LinggouDoaSource::stats() const {
    std::lock_guard<std::mutex> lock(stats_mu_);
    return stats_;
}

void LinggouDoaSource::readLoop() {
    WakeupCallback cb;
    MuteGateFn gate_fn;
    {
        std::lock_guard<std::mutex> lock(cb_mu_);
        cb = cb_;
        gate_fn = mute_gate_;
    }

    linggou::FrameParser parser(cfg_.parser_cfg);
    std::vector<linggou::Frame> frames;
    frames.reserve(8U);
    uint8_t rx_buf[512];
    core::SteadyMs last_wakeup_ms = -1000000;

    while (!stop_requested_.load(std::memory_order_acquire)) {
        std::size_t n = 0;
        const core::Status st =
            transport_->readSome(rx_buf, sizeof(rx_buf), cfg_.read_timeout_ms, n);
        if (stop_requested_.load(std::memory_order_acquire)) {
            break;
        }

        const core::SteadyMs t_now = nowMs();
        frames.clear();

        if (!st.ok()) {
            if (st.code == core::ErrorCode::kTimeout) {
                (void)parser.flushStale(t_now, frames);
            } else {
                {
                    std::lock_guard<std::mutex> lock(stats_mu_);
                    ++stats_.io_errors;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
                continue;
            }
        } else if (n > 0U) {
            (void)parser.feed(rx_buf, n, frames, t_now);
        }

        // 同步解析器健康统计
        {
            const auto& ps = parser.stats();
            std::lock_guard<std::mutex> lock(stats_mu_);
            stats_.frames_parsed = ps.frames_parsed;
            stats_.checksum_errors = ps.checksum_errors;
            stats_.noise_bytes_skipped = ps.noise_bytes_skipped;
        }

        for (const auto& f : frames) {
            if (f.msg_type == linggou::kHandshake) {
                if (cfg_.auto_handshake_ack) {
                    const auto ack = linggou::encodeHandshakeAck(f.msg_id);
                    if (writeFrameLocked(ack).ok()) {
                        std::lock_guard<std::mutex> lock(stats_mu_);
                        ++stats_.handshake_acks_sent;
                    }
                }
                continue;
            }

            if (f.msg_type == linggou::kUserData) {
                const std::string text(reinterpret_cast<const char*>(f.payload.data()),
                                       f.payload.size());
                linggou::UserAck ack{};
                if (linggou::parseUserAckJson(text, ack).ok()) {
                    ack.msg_id = f.msg_id;
                    bool notify = false;
                    {
                        std::lock_guard<std::mutex> lock(ack_mu_);
                        if (waiting_ack_ && waiting_ack_id_ == f.msg_id) {
                            received_ack_ = std::move(ack);
                            notify = true;
                        }
                    }
                    if (notify) {
                        ack_cv_.notify_all();
                    }
                }
                continue;
            }

            if (f.msg_type == linggou::kWakeupEvent) {
                const std::string text(reinterpret_cast<const char*>(f.payload.data()),
                                       f.payload.size());
                linggou::WakeupEvent ev{};
                if (!linggou::parseWakeupEventJson(text, ev).ok()) {
                    std::lock_guard<std::mutex> lock(stats_mu_);
                    ++stats_.wakeup_parse_errors;
                    continue;
                }
                ev.timestamp_ms = t_now;
                ev.msg_id = f.msg_id;

                if (cfg_.min_score > 0.0f && ev.has_score && ev.score < cfg_.min_score) {
                    std::lock_guard<std::mutex> lock(stats_mu_);
                    ++stats_.wakeup_filtered_score;
                    continue;
                }
                if (gate_fn && gate_fn(t_now)) {
                    std::lock_guard<std::mutex> lock(stats_mu_);
                    ++stats_.wakeup_filtered_gate;
                    continue;
                }
                if (cfg_.cooldown_ms > 0 && (t_now - last_wakeup_ms) < cfg_.cooldown_ms) {
                    std::lock_guard<std::mutex> lock(stats_mu_);
                    ++stats_.wakeup_filtered_cooldown;
                    continue;
                }

                last_wakeup_ms = t_now;
                {
                    std::lock_guard<std::mutex> lock(stats_mu_);
                    ++stats_.wakeup_events;
                    stats_.has_last_event = true;
                    stats_.last_event = ev;
                }

                // CS-002：锁外派发回调
                if (cb) {
                    cb(ev);
                }
            }
        }
    }
}

}  // namespace luma::perception
