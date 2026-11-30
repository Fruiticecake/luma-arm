#pragma once

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <optional>
#include <utility>

namespace luma::app {

// ============================================================================
// LatestFrameSlot<T>：线程安全 Drop-Oldest 单槽位容器（CS-007 落点）
//
// 设计目的：
//   抓帧线程与推理/控制线程解耦。生产者高速写入最新帧时直接覆写尚未被消费的旧帧，
//   确保下游消费端永远拿到“此刻物理世界最新一帧”，彻底消灭 V4L2 历史帧积压过冲。
// ============================================================================
template <typename T>
class LatestFrameSlot {
public:
    LatestFrameSlot() = default;
    ~LatestFrameSlot() { close(); }

    LatestFrameSlot(const LatestFrameSlot&) = delete;
    LatestFrameSlot& operator=(const LatestFrameSlot&) = delete;

    void publish(T item) {
        {
            std::lock_guard<std::mutex> lock(mu_);
            if (closed_) {
                return;
            }
            if (slot_.has_value()) {
                ++dropped_count_;
            }
            slot_.emplace(std::move(item));
            ++seq_;
            ++published_count_;
        }
        cv_.notify_one();
    }

    bool tryTake(T& out, uint64_t* out_seq = nullptr) {
        std::lock_guard<std::mutex> lock(mu_);
        if (!slot_.has_value()) {
            return false;
        }
        out = std::move(*slot_);
        slot_.reset();
        if (out_seq != nullptr) {
            *out_seq = seq_;
        }
        return true;
    }

    bool waitTake(T& out, int timeout_ms, uint64_t* out_seq = nullptr) {
        std::unique_lock<std::mutex> lock(mu_);
        const auto pred = [this]() { return closed_ || slot_.has_value(); };
        if (timeout_ms < 0) {
            cv_.wait(lock, pred);
        } else {
            cv_.wait_for(lock, std::chrono::milliseconds(timeout_ms), pred);
        }
        if (!slot_.has_value()) {
            return false;
        }
        out = std::move(*slot_);
        slot_.reset();
        if (out_seq != nullptr) {
            *out_seq = seq_;
        }
        return true;
    }

    void close() {
        {
            std::lock_guard<std::mutex> lock(mu_);
            closed_ = true;
            slot_.reset();
        }
        cv_.notify_all();
    }

    void resetOpen() {
        std::lock_guard<std::mutex> lock(mu_);
        closed_ = false;
    }

    bool isClosed() const {
        std::lock_guard<std::mutex> lock(mu_);
        return closed_;
    }

    uint64_t publishedCount() const {
        std::lock_guard<std::mutex> lock(mu_);
        return published_count_;
    }

    uint64_t droppedCount() const {
        std::lock_guard<std::mutex> lock(mu_);
        return dropped_count_;
    }

private:
    mutable std::mutex mu_;
    std::condition_variable cv_;
    std::optional<T> slot_;
    uint64_t seq_ = 0;
    uint64_t published_count_ = 0;
    uint64_t dropped_count_ = 0;
    bool closed_ = false;
};

}  // namespace luma::app
