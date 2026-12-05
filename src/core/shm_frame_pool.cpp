#include "luma/core/shm_frame_pool.hpp"

#include <cerrno>
#include <cstring>
#include <new>

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

namespace luma::core {

namespace {

constexpr uint32_t kMaxSlotCount = 64U;
constexpr uint32_t kMaxSlotCapacity = 32U * 1024U * 1024U;  // 单槽上限 32 MiB

uint64_t packLatest(uint32_t slot_id, uint32_t seq) noexcept {
    return (static_cast<uint64_t>(slot_id) << 32U) | static_cast<uint64_t>(seq);
}

void unpackLatest(uint64_t packed, uint32_t& out_slot_id, uint32_t& out_seq) noexcept {
    out_slot_id = static_cast<uint32_t>(packed >> 32U);
    out_seq = static_cast<uint32_t>(packed & 0xFFFFFFFFULL);
}

bool isValidShmName(const std::string& name) noexcept {
    return name.size() >= 2U && name[0] == '/' && name.find('/', 1U) == std::string::npos;
}

inline void seqlockReadFence() noexcept {
#if defined(__SANITIZE_THREAD__)
    // GCC TSan 尚不支持 atomic_thread_fence（-Wtsan）；TSan 仅在 x86-64 TSO 测试门禁运行，
    // 真实 ARM64/Release/ASan 构建全部保留硬件级 acquire 栅栏（ARM64 dmb ishld）。
    std::atomic_signal_fence(std::memory_order_acquire);
#else
    std::atomic_thread_fence(std::memory_order_acquire);
#endif
}

}  // namespace

std::size_t ShmFramePool::alignedSlotStride(uint32_t slot_capacity) noexcept {
    const std::size_t raw = sizeof(ShmSlotHeader) + static_cast<std::size_t>(slot_capacity);
    return (raw + 63U) & ~static_cast<std::size_t>(63U);
}

std::size_t ShmFramePool::computeTotalBytes(uint32_t slot_count, uint32_t slot_capacity) noexcept {
    return sizeof(ShmPoolHeader) +
           static_cast<std::size_t>(slot_count) * alignedSlotStride(slot_capacity);
}

ShmFramePool::~ShmFramePool() {
    if (base_addr_ != nullptr && mapped_bytes_ > 0) {
        (void)::munmap(base_addr_, mapped_bytes_);
        base_addr_ = nullptr;
    }
    if (is_writer_ && unlink_on_destroy_ && !shm_name_.empty()) {
        (void)::shm_unlink(shm_name_.c_str());
    }
}

ShmPoolHeader* ShmFramePool::poolHeader() const noexcept {
    return static_cast<ShmPoolHeader*>(base_addr_);
}

ShmSlotHeader* ShmFramePool::slotHeader(uint32_t slot_id) const noexcept {
    auto* raw = static_cast<uint8_t*>(base_addr_) + sizeof(ShmPoolHeader) +
                static_cast<std::size_t>(slot_id) * slot_stride_;
    return reinterpret_cast<ShmSlotHeader*>(raw);
}

uint8_t* ShmFramePool::slotPixels(uint32_t slot_id) const noexcept {
    return reinterpret_cast<uint8_t*>(slotHeader(slot_id)) + sizeof(ShmSlotHeader);
}

Status ShmFramePool::create(const std::string& shm_name,
                            uint8_t camera_id,
                            uint32_t slot_count,
                            uint32_t slot_capacity,
                            std::unique_ptr<ShmFramePool>& out,
                            bool unlink_on_destroy) {
    out.reset();
    if (!isValidShmName(shm_name)) {
        return Status::Error(ErrorCode::kInvalidArg,
                             "shm_name must start with single '/' (e.g. /luma_shm_global)");
    }
    if (slot_count < 2U || slot_count > kMaxSlotCount) {
        return Status::Error(ErrorCode::kInvalidArg, "slot_count must be in [2, 64]");
    }
    if (slot_capacity == 0U || slot_capacity > kMaxSlotCapacity) {
        return Status::Error(ErrorCode::kInvalidArg, "slot_capacity out of range");
    }

    const std::size_t total_bytes = computeTotalBytes(slot_count, slot_capacity);

    // 先 unlink 旧路径：Linux inode 引用计数保证旧读者继续安全读旧映射不触发 SIGBUS，
    // 新写者拿到 100% 干净的新共享内存，彻底清除上次崩溃残留的奇数脏槽。
    (void)::shm_unlink(shm_name.c_str());

    const int fd = ::shm_open(shm_name.c_str(), O_CREAT | O_EXCL | O_RDWR, 0644);
    if (fd < 0) {
        return Status::Error(ErrorCode::kIoError, "shm_open(create) failed");
    }

    if (::ftruncate(fd, static_cast<off_t>(total_bytes)) < 0) {
        ::close(fd);
        (void)::shm_unlink(shm_name.c_str());
        return Status::Error(ErrorCode::kIoError, "ftruncate(shm) failed");
    }

    void* addr = ::mmap(nullptr, total_bytes, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    ::close(fd);
    if (addr == MAP_FAILED) {
        (void)::shm_unlink(shm_name.c_str());
        return Status::Error(ErrorCode::kIoError, "mmap(PROT_READ|PROT_WRITE) failed");
    }

    const uint32_t pid = static_cast<uint32_t>(::getpid());
    std::unique_ptr<ShmFramePool> pool(new ShmFramePool());
    pool->shm_name_ = shm_name;
    pool->is_writer_ = true;
    pool->unlink_on_destroy_ = unlink_on_destroy;
    pool->writer_pid_ = pid;
    pool->camera_id_ = camera_id;
    pool->slot_count_ = slot_count;
    pool->slot_capacity_ = slot_capacity;
    pool->slot_stride_ = alignedSlotStride(slot_capacity);
    pool->mapped_bytes_ = total_bytes;
    pool->base_addr_ = addr;

    auto* hdr = new (pool->poolHeader()) ShmPoolHeader{};
    hdr->magic = kShmPoolMagic;
    hdr->version = kShmPoolVersion;
    hdr->slot_count = slot_count;
    hdr->slot_capacity = slot_capacity;
    hdr->camera_id = camera_id;
    std::memset(hdr->reserved_pad, 0, sizeof(hdr->reserved_pad));
    hdr->writer_pid = pid;
    hdr->latest_packed.store(0ULL, std::memory_order_relaxed);

    for (uint32_t i = 0; i < slot_count; ++i) {
        auto* sh = new (pool->slotHeader(i)) ShmSlotHeader{};
        sh->seq.store(0U, std::memory_order_relaxed);
        sh->reserved = 0U;
        sh->meta = FrameMeta{};
    }

    // 所有头字段初始化完成后 release 发布 ready=1
    hdr->ready.store(1U, std::memory_order_release);

    out = std::move(pool);
    return Status::Ok();
}

Status ShmFramePool::attach(const std::string& shm_name, std::unique_ptr<ShmFramePool>& out) {
    out.reset();
    if (!isValidShmName(shm_name)) {
        return Status::Error(ErrorCode::kInvalidArg, "invalid shm_name");
    }

    // 硬件 MMU 只读隔离：只读打开 + PROT_READ，读者任何越界写尝试都由硬件拦截
    const int fd = ::shm_open(shm_name.c_str(), O_RDONLY, 0);
    if (fd < 0) {
        return Status::Error(ErrorCode::kNotFound, "shm_open(attach) failed");
    }

    struct stat st{};
    if (::fstat(fd, &st) < 0 || st.st_size < static_cast<off_t>(sizeof(ShmPoolHeader))) {
        ::close(fd);
        return Status::Error(ErrorCode::kProtocolError, "shm size smaller than ShmPoolHeader");
    }

    const auto mapped_size = static_cast<std::size_t>(st.st_size);
    void* addr = ::mmap(nullptr, mapped_size, PROT_READ, MAP_SHARED, fd, 0);
    ::close(fd);
    if (addr == MAP_FAILED) {
        return Status::Error(ErrorCode::kIoError, "mmap(PROT_READ) failed");
    }

    const auto* hdr = static_cast<const ShmPoolHeader*>(addr);
    if (hdr->ready.load(std::memory_order_acquire) != 1U || hdr->magic != kShmPoolMagic ||
        hdr->version != kShmPoolVersion || hdr->slot_count < 2U ||
        hdr->slot_count > kMaxSlotCount || hdr->slot_capacity == 0U ||
        hdr->slot_capacity > kMaxSlotCapacity) {
        (void)::munmap(addr, mapped_size);
        return Status::Error(ErrorCode::kProtocolError, "invalid or unready ShmPoolHeader");
    }

    const std::size_t expected_bytes = computeTotalBytes(hdr->slot_count, hdr->slot_capacity);
    if (mapped_size < expected_bytes) {
        (void)::munmap(addr, mapped_size);
        return Status::Error(ErrorCode::kProtocolError, "shm mapped size smaller than declared slots");
    }

    std::unique_ptr<ShmFramePool> pool(new ShmFramePool());
    pool->shm_name_ = shm_name;
    pool->is_writer_ = false;
    pool->unlink_on_destroy_ = false;
    pool->writer_pid_ = hdr->writer_pid;
    pool->camera_id_ = hdr->camera_id;
    pool->slot_count_ = hdr->slot_count;
    pool->slot_capacity_ = hdr->slot_capacity;
    pool->slot_stride_ = alignedSlotStride(hdr->slot_capacity);
    pool->mapped_bytes_ = mapped_size;
    pool->base_addr_ = addr;

    out = std::move(pool);
    return Status::Ok();
}

Status ShmFramePool::writeFrame(const FrameMeta& meta,
                                const uint8_t* pixels,
                                std::size_t bytes,
                                FrameRef& out_ref) {
    if (!is_writer_ || base_addr_ == nullptr) {
        return Status::Error(ErrorCode::kNotSupported, "read-only ShmFramePool cannot write");
    }
    if (bytes > slot_capacity_) {
        return Status::Error(ErrorCode::kInvalidArg, "frame bytes exceed slot_capacity");
    }
    if (bytes > 0 && pixels == nullptr) {
        return Status::Error(ErrorCode::kInvalidArg, "null pixel buffer with non-zero bytes");
    }

    const uint32_t slot_id = next_slot_ % slot_count_;
    next_slot_ = (slot_id + 1U) % slot_count_;

    ShmSlotHeader* sh = slotHeader(slot_id);
    uint32_t cur_seq = sh->seq.load(std::memory_order_relaxed);
    // 跳过 0 回绕（0 保留为“空槽未写过”）
    if (cur_seq >= 0xFFFFFFFCU) {
        cur_seq = 0U;
    }
    const uint32_t odd_seq = cur_seq + 1U;
    const uint32_t even_seq = cur_seq + 2U;

    // 1. 先置奇数（写入中）：acq_rel RMW 阻止后续像素写入重排到奇数发布之前（含 ARM64 弱序）
    (void)sh->seq.exchange(odd_seq, std::memory_order_acq_rel);

    // 2. 写入元数据与像素载荷
    FrameMeta stored_meta = meta;
    stored_meta.data_bytes = static_cast<uint32_t>(bytes);
    stored_meta.camera_id = camera_id_;
    sh->meta = stored_meta;
    if (bytes > 0) {
        std::memcpy(slotPixels(slot_id), pixels, bytes);
    }

    // 3. release store（ARM64 stlr）确保全部像素对其他核可见后再翻转偶数版本（可读）
    sh->seq.store(even_seq, std::memory_order_release);

    // 4. 单 64-bit 原子更新最新帧索引，供 readLatest() 无撕裂获取
    poolHeader()->latest_packed.store(packLatest(slot_id, even_seq), std::memory_order_release);

    out_ref.slot_id = slot_id;
    out_ref.seq = even_seq;
    out_ref.timestamp_ms = stored_meta.timestamp_ms;
    return Status::Ok();
}

Status ShmFramePool::readFrame(const FrameRef& ref,
                               FrameMeta& out_meta,
                               std::vector<uint8_t>& out_pixels) const {
    if (base_addr_ == nullptr) {
        return Status::Error(ErrorCode::kNotConnected, "ShmFramePool not mapped");
    }
    if (ref.slot_id >= slot_count_ || ref.seq == 0U || (ref.seq & 1U) != 0U) {
        return Status::Error(ErrorCode::kInvalidArg, "invalid FrameRef");
    }

    const ShmSlotHeader* sh = slotHeader(ref.slot_id);

    // Step 1: 读前校验——若为奇数（写入中/写者崩溃）或已被套圈覆写，立刻失败返回，零自旋
    const uint32_t s1 = sh->seq.load(std::memory_order_acquire);
    if ((s1 & 1U) != 0U || s1 != ref.seq) {
        return Status::Error(ErrorCode::kStaleFrame, "slot writing or overwritten before read");
    }

    // Step 2: 拷贝元数据并先守边界（防止并发覆写瞬间读出越界 data_bytes 引发越界拷贝）
    FrameMeta local_meta{};
    std::memcpy(&local_meta, &sh->meta, sizeof(FrameMeta));
    if (local_meta.data_bytes > slot_capacity_) {
        return Status::Error(ErrorCode::kStaleFrame, "corrupted data_bytes during concurrent write");
    }

    out_pixels.resize(local_meta.data_bytes);
    if (local_meta.data_bytes > 0) {
        std::memcpy(out_pixels.data(), slotPixels(ref.slot_id), local_meta.data_bytes);
    }

    // Step 3: 读后 acquire 屏障 + 二次校验 seq，若读期间被写者覆写撕裂则立即丢弃脏数据
    seqlockReadFence();
    const uint32_t s2 = sh->seq.load(std::memory_order_acquire);
    if (s1 != s2) {
        out_pixels.clear();
        return Status::Error(ErrorCode::kStaleFrame, "frame torn by concurrent writer");
    }

    out_meta = local_meta;
    return Status::Ok();
}

Status ShmFramePool::readLatest(FrameMeta& out_meta,
                                std::vector<uint8_t>& out_pixels,
                                FrameRef* out_ref,
                                uint32_t max_retries) const {
    if (base_addr_ == nullptr) {
        return Status::Error(ErrorCode::kNotConnected, "ShmFramePool not mapped");
    }
    const uint32_t attempts = (max_retries == 0U) ? 1U : max_retries;

    for (uint32_t i = 0; i < attempts; ++i) {
        const uint64_t packed = poolHeader()->latest_packed.load(std::memory_order_acquire);
        uint32_t slot_id = 0;
        uint32_t seq = 0;
        unpackLatest(packed, slot_id, seq);
        if (seq == 0U) {
            return Status::Error(ErrorCode::kNotFound, "no frame written yet");
        }

        FrameRef ref{};
        ref.slot_id = slot_id;
        ref.seq = seq;
        const Status st = readFrame(ref, out_meta, out_pixels);
        if (st.ok()) {
            if (out_ref != nullptr) {
                ref.timestamp_ms = out_meta.timestamp_ms;
                *out_ref = ref;
            }
            return Status::Ok();
        }
        if (st.code != ErrorCode::kStaleFrame) {
            return st;
        }
    }

    return Status::Error(ErrorCode::kStaleFrame, "readLatest exceeded bounded retries");
}

Status ShmFramePool::peekWriterPid(const std::string& shm_name, uint32_t& out_pid) {
    out_pid = 0;
    if (!isValidShmName(shm_name)) {
        return Status::Error(ErrorCode::kInvalidArg, "invalid shm_name");
    }

    const int fd = ::shm_open(shm_name.c_str(), O_RDONLY, 0);
    if (fd < 0) {
        return Status::Error(ErrorCode::kNotFound, "shm_open(peekWriterPid) failed");
    }

    struct stat st{};
    if (::fstat(fd, &st) < 0 || st.st_size < static_cast<off_t>(sizeof(ShmPoolHeader))) {
        ::close(fd);
        return Status::Error(ErrorCode::kProtocolError, "shm size smaller than ShmPoolHeader");
    }

    void* addr = ::mmap(nullptr, sizeof(ShmPoolHeader), PROT_READ, MAP_SHARED, fd, 0);
    ::close(fd);
    if (addr == MAP_FAILED) {
        return Status::Error(ErrorCode::kIoError, "mmap(peekWriterPid) failed");
    }

    const auto* hdr = static_cast<const ShmPoolHeader*>(addr);
    const bool valid = (hdr->ready.load(std::memory_order_acquire) == 1U) &&
                       (hdr->magic == kShmPoolMagic) && (hdr->version == kShmPoolVersion);
    const uint32_t pid = hdr->writer_pid;
    (void)::munmap(addr, sizeof(ShmPoolHeader));

    if (!valid) {
        return Status::Error(ErrorCode::kProtocolError, "invalid or unready ShmPoolHeader");
    }
    out_pid = pid;
    return Status::Ok();
}

Status ShmFramePool::debugSimulateMidWriteCrash(uint32_t slot_id) {
    if (!is_writer_ || base_addr_ == nullptr) {
        return Status::Error(ErrorCode::kNotSupported, "writer-only debug hook");
    }
    if (slot_id >= slot_count_) {
        return Status::Error(ErrorCode::kInvalidArg, "slot_id out of range");
    }
    ShmSlotHeader* sh = slotHeader(slot_id);
    const uint32_t cur = sh->seq.load(std::memory_order_relaxed);
    if ((cur & 1U) == 0U) {
        sh->seq.store(cur + 1U, std::memory_order_release);
    }
    return Status::Ok();
}

}  // namespace luma::core
