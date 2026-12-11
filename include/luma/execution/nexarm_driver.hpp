#pragma once

#include <cstdint>
#include <vector>

#include "luma/core/types.hpp"
#include "luma/execution/nexarm_protocol.hpp"
#include "luma/hal/transport.hpp"
#include "luma/safety/safety_guard.hpp"

namespace luma::execution {

// ============================================================================
// NexArmDriver：机械臂高层驱动（全系统唯一允许写硬件链路的“单出口”）
//
// 依赖关系（严格无环 DAG）：
//   - 注入 hal::ITransport&（USB 串口 / Wi-Fi TCP / Mock 单测无感切换）
//   - 内置 safety::SafetyGuard（任何 move* 指令发出前强制拦截，绝不绕过）
// ============================================================================
class NexArmDriver {
public:
    // ISS-014/ISS-015: 低力矩折返包络水平半径上限（mm），避免肩部舵机 ID2 热衰减期间二次悬臂过载
    static constexpr float kLowTorqueFoldbackMaxRadiusMm = 250.0f;

    explicit NexArmDriver(hal::ITransport& transport,
                          safety::SafetyGuard guard = safety::SafetyGuard());

    // 作用：复位协议解析器并打开底层物理连接。
    core::Status connect();

    // 作用：关闭物理连接。
    void disconnect();

    // 作用：查询底层传输是否处于打开状态。
    bool isConnected() const;

    // 作用：只读查询——获取主板双芯片固件版本（零运动）。
    core::Status getFirmwareVersion(proto::FirmwareVersion& out, int timeout_ms = 1000);

    // 作用：只读查询——获取当前供电电压 mV（零运动）。
    core::Status getBatteryVoltageMv(uint16_t& out_mv, int timeout_ms = 1000);

    // 作用：只读查询——获取当前 6D 位姿与 6 舵机实时脉冲，填充至核心 DTO ArmStateMsg（零运动）。
    core::Status getCurrentState(core::ArmStateMsg& out, int timeout_ms = 1000);

    // 作用：闭环读回校验——查询 0x0B 当前实际位姿，并经 SafetyGuard::validatePoseReadback 检测
    //       肩部舵机 ID2 热衰减/欠抬导致的 Z 轴异常下垂（超限返回 kSafetyViolation 并累加计数）。
    core::Status verifyPoseReadback(const core::ArmPose& commanded,
                                    core::ArmStateMsg& out_state,
                                    int timeout_ms = 1000);

    // 作用：安全移动至绝对笛卡尔目标位姿（必须先过 SafetyGuard::validatePose，违规 0 字节发出）。
    core::Status moveToPose(const core::ArmPose& target, uint16_t duration_ms);

    // 作用：热下垂/欠抬后的低力矩折返指令——强制要求折返位姿同时通过 SafetyGuard 与
    //       水平悬臂半径 <= kLowTorqueFoldbackMaxRadiusMm (250mm) 校验，违规 0 字节发出。
    core::Status foldbackToSafePose(const core::ArmPose& safe_pose, uint16_t duration_ms = 1200);

    // 作用：安全移动单颗舵机至目标脉冲（必须先过 SafetyGuard::validateSingleServo，违规 0 字节发出）。
    core::Status moveSingleServo(uint8_t servo_id, int16_t pulse, uint16_t duration_ms);

    // 作用：开关舵机力矩（false=紧急卸力急停，true=重新锁止；急停指令不受运动限位阻塞）。
    core::Status setTorque(bool enable);

    // 作用：返回累计检测到的闭环读回 Z 轴下垂违规次数。
    uint64_t droopViolationCount() const noexcept { return droop_violation_count_; }

    // 作用：只读访问当前驱动持有的 SafetyGuard 实例。
    const safety::SafetyGuard& safetyGuard() const noexcept { return guard_; }

private:
    core::Status sendAndWaitReply(uint8_t cmd, const std::vector<uint8_t>& payload,
                                  proto::Frame& out_reply, int timeout_ms);

    hal::ITransport& transport_;
    safety::SafetyGuard guard_;
    proto::FrameParser parser_;
    uint64_t droop_violation_count_ = 0;
};

}  // namespace luma::execution
