#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "luma/core/types.hpp"

namespace luma::core {

// ============================================================================
// ShmFramePool 共享内存布局常量与帧元数据（Stage 2.3 架构定稿）
//
// 双摄隔离策略：
//   全局眼（IMX415）与腕部眼（UVC）各自独立建池（如 /luma_shm_global、/luma_shm_wrist），
//   防止高频腕部眼 30fps 环形覆写饿死低频全局眼最新帧，且可按分辨率分别配置槽容量。
// ============================================================================
constexpr uint32_t kShmPoolMagic = 0x4C554650U;  // ASCII "LUFP"
constexpr uint32_t kShmPoolVersion = 1U;
constexpr uint32_t kShmDefaultSlotCount = 4U;

struct FrameMeta {
    uint32_t width = 0;
    uint32_t height = 0;
    uint32_t stride = 0;
    uint32_t data_bytes = 0;
    PixelFormat format = PixelFormat::kNv12;
    uint8_t camera_id = 0;
    uint8_t reserved[2] = {0};
    SteadyMs timestamp_ms = 0;
};
static_assert(sizeof(FrameMeta) == 32 && std::is_trivially_copyable_v<FrameMeta>);

// 64B 缓存行对齐的共享池总头（消除多核伪共享）
struct alignas(64) ShmPoolHeader {
    uint32_t magic;
    uint32_t version;
    uint32_t slot_count;
    uint32_t slot_capacity;
    uint8_t camera_id;
    uint8_t reserved_pad[3];
    uint32_t writer_pid;
    // 单 64-bit 无锁原子打包：(uint64_t(slot_id) << 32) | even_seq，杜绝 slot 与 seq 读取撕裂
    std::atomic<uint64_t> latest_packed;
    std::atomic<uint32_t> ready;  // 仅在全部头字段初始化完毕后 release 置 1
};
static_assert(sizeof(ShmPoolHeader) == 64);
static_assert(std::atomic<uint32_t>::is_always_lock_free);
static_assert(std::atomic<uint64_t>::is_always_lock_free);

// 64B 缓存行对齐的单槽头（奇偶 Seqlock：偶数=稳定可读，奇数=写者写入中或异常中断）
struct alignas(64) ShmSlotHeader {
    std::atomic<uint32_t> seq;
    uint32_t reserved;
    FrameMeta meta;
};
static_assert(sizeof(ShmSlotHeader) == 64);

// ============================================================================
// ShmFramePool：POSIX 共享内存单写者多读者无锁 Seqlock 大帧池
//
// 核心安全与并发不变量：
//   1. 硬件级权限隔离：写者 (visiond) PROT_READ|PROT_WRITE，读者 (braind) 强制 PROT_READ；
//   2. 零跨进程互斥锁：彻底免疫写者持锁被 SIGKILL 导致死锁；
//   3. 零撕裂、零死循环：读者检测奇数 seq 或前后 seq 不一致立刻放弃并返回 kStaleFrame；
//      readLatest() 严格有界重试（默认最多 3 次），写者死在奇数态也绝不卡死读者；
//   4. 写者重启安全：create() 先 shm_unlink 旧名字再建新 inode，旧读者不触发 SIGBUS。
// ============================================================================
class ShmFramePool {
public:
    ~ShmFramePool();

    ShmFramePool(const ShmFramePool&) = delete;
    ShmFramePool& operator=(const ShmFramePool&) = delete;

    // 写者创建（visiond）：先 shm_unlink 同名旧对象再新建并初始化，默认析构时自动 unlink
    static Status create(const std::string& shm_name,
                         uint8_t camera_id,
                         uint32_t slot_count,
                         uint32_t slot_capacity,
                         std::unique_ptr<ShmFramePool>& out,
                         bool unlink_on_destroy = true);

    // 只读读者附着（braind / 旁路 HUD）：O_RDONLY + mmap(PROT_READ)
    static Status attach(const std::string& shm_name, std::unique_ptr<ShmFramePool>& out);

    // 写者接口：单写者轮转写下一个槽位，返回 16B FrameRef 供 UdsMessageBus 轻量化广播
    Status writeFrame(const FrameMeta& meta,
                      const uint8_t* pixels,
                      std::size_t bytes,
                      FrameRef& out_ref);

    // 读者接口：按 UDS 收到的精确 FrameRef 零锁读取；若被覆写、写入中或撕裂返回 kStaleFrame
    Status readFrame(const FrameRef& ref,
                     FrameMeta& out_meta,
                     std::vector<uint8_t>& out_pixels) const;

    // 读者接口：抓取最新一帧（供全景安全复检与旁路图传）；有界重试防写者死于奇数态死循环
    Status readLatest(FrameMeta& out_meta,
                      std::vector<uint8_t>& out_pixels,
                      FrameRef* out_ref = nullptr,
                      uint32_t max_retries = 3U) const;

    // 窥探指定共享内存池当前的写者 PID（零破坏现有 ShmPoolHeader 布局）
    static Status peekWriterPid(const std::string& shm_name, uint32_t& out_pid);

    // 测试注入钩子（仅写者可调）：将指定槽的 seq 置为奇数以模拟写者在半写时 SIGKILL 崩溃
    Status debugSimulateMidWriteCrash(uint32_t slot_id);

    bool isWriter() const noexcept { return is_writer_; }
    uint32_t writerPid() const noexcept { return writer_pid_; }
    uint8_t cameraId() const noexcept { return camera_id_; }
    uint32_t slotCount() const noexcept { return slot_count_; }
    uint32_t slotCapacity() const noexcept { return slot_capacity_; }
    std::size_t mappedBytes() const noexcept { return mapped_bytes_; }
    const std::string& shmName() const noexcept { return shm_name_; }

private:
    ShmFramePool() = default;

    static std::size_t alignedSlotStride(uint32_t slot_capacity) noexcept;
    static std::size_t computeTotalBytes(uint32_t slot_count, uint32_t slot_capacity) noexcept;

    ShmPoolHeader* poolHeader() const noexcept;
    ShmSlotHeader* slotHeader(uint32_t slot_id) const noexcept;
    uint8_t* slotPixels(uint32_t slot_id) const noexcept;

    std::string shm_name_;
    bool is_writer_ = false;
    bool unlink_on_destroy_ = false;
    uint32_t writer_pid_ = 0;
    uint8_t camera_id_ = 0;
    uint32_t slot_count_ = 0;
    uint32_t slot_capacity_ = 0;
    std::size_t slot_stride_ = 0;
    std::size_t mapped_bytes_ = 0;
    uint32_t next_slot_ = 0;
    void* base_addr_ = nullptr;
};

}  // namespace luma::core
