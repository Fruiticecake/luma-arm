#pragma once

#include "luma/core/types.hpp"

namespace luma::algo {

/**
 * @brief 时间窗防抖配置（双边迟滞：进入与退出可独立配置时长）。
 */
struct DebounceConfig {
    int64_t on_hold_ms = 3000;   // raw_active 连续为 true 满该时长才翻转为 true
    int64_t off_hold_ms = 1500;  // raw_active 连续为 false 满该时长才翻转为 false
};

/**
 * @brief 基于单调时钟的迟滞时间窗防抖器（Time Debouncer）。
 *
 * 设计目的：
 *   视觉识别在真实光照/遮挡下会出现 1~2 帧偶发误检或漏检，直接驱动状态机会导致
 *   伴读灯/语音频繁闪烁。通过记录候选目标状态开始持续的时间点 pending_since_ms_，
 *   只有持续满足 hold 时长才提交稳定状态 state_。
 *
 * 工程规范（CS-004）：
 *   外部必须传入基于 std::chrono::steady_clock 的 core::SteadyMs，严禁在模块内偷取
 *   系统墙上时钟，以确保状态演进完全确定、可单元测试复现且抗 NTP 跳变。
 */
class TimeDebouncer {
public:
    /**
     * @brief 构造防抖器（负值阈值将被钳位为 0）。
     */
    explicit TimeDebouncer(DebounceConfig cfg = {}) noexcept;

    /**
     * @brief 喂入最新原始布尔观测与当前单调毫秒时间戳，返回消抖后的稳定状态。
     * @param raw_active 当前帧原始观测（如人+书同时在桌面）
     * @param now_ms     当前单调毫秒时间戳
     * @return 更新后的稳定状态 state_
     */
    bool update(bool raw_active, core::SteadyMs now_ms) noexcept;

    /**
     * @brief 获取当前已提交的稳定状态（只读，不推进时间）。
     */
    bool state() const noexcept { return state_; }

    /**
     * @brief 立即重置稳定状态并清空所有待定跳变计时器。
     */
    void reset(bool initial_state = false) noexcept;

private:
    DebounceConfig cfg_{};
    bool state_ = false;
    bool has_pending_ = false;
    bool pending_target_ = false;
    core::SteadyMs pending_since_ms_ = 0;
};

}  // namespace luma::algo
