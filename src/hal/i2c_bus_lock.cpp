#include "luma/hal/i2c_bus_lock.hpp"

#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <thread>

namespace luma::hal {

I2cBusLock::I2cBusLock(const std::string& lock_path, int64_t timeout_ms) noexcept {
    if (lock_path.empty()) {
        return;
    }
    fd_ = ::open(lock_path.c_str(), O_CREAT | O_RDWR | O_CLOEXEC, 0666);
    if (fd_ < 0) {
        return;
    }

    const auto deadline =
        std::chrono::steady_clock::now() +
        std::chrono::milliseconds(timeout_ms < 0 ? 0 : timeout_ms);

    while (true) {
        if (::flock(fd_, LOCK_EX | LOCK_NB) == 0) {
            locked_ = true;
            return;
        }
        if (errno == EINTR) {
            continue;
        }
        if (errno != EWOULDBLOCK) {
            break;
        }
        if (std::chrono::steady_clock::now() >= deadline) {
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }

    ::close(fd_);
    fd_ = -1;
}

I2cBusLock::~I2cBusLock() {
    if (fd_ >= 0) {
        if (locked_) {
            (void)::flock(fd_, LOCK_UN);
        }
        ::close(fd_);
        fd_ = -1;
    }
    locked_ = false;
}

}  // namespace luma::hal
