#pragma once

#include <cstdint>
#include <string>

namespace luma::hal {

// ============================================================================
// I2cBusLock：跨进程 RAII flock 文件锁
//
// 用于多进程隔离模式下串行保护 RK3588 共享 /dev/i2c-7（ES8388 与 IMX415 共线）：
// 持有锁的进程即使被 kill -9 强杀，Linux 内核也会在关闭 fd 时自动释放 flock，
// 彻底杜绝跨进程死锁。
// ============================================================================
class I2cBusLock {
public:
    explicit I2cBusLock(const std::string& lock_path = "/tmp/luma_i2c7.lock",
                        int64_t timeout_ms = 200) noexcept;
    ~I2cBusLock();

    I2cBusLock(const I2cBusLock&) = delete;
    I2cBusLock& operator=(const I2cBusLock&) = delete;

    bool isLocked() const noexcept { return locked_; }

private:
    int fd_ = -1;
    bool locked_ = false;
};

}  // namespace luma::hal
