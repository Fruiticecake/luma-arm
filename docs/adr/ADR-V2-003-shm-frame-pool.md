# ADR-V2-003：Stage 2.3 `ShmFramePool` POSIX 共享内存无锁大帧池架构决策

- **状态**：已拍板实现与验收（2026-12-04）
- **决策主笔**：项目架构师（用户）主导定稿
- **前置基线**：[ADR-V2-002-uds-message-bus.md](ADR-V2-002-uds-message-bus.md)

---

## 一、背景与设计目标

`luma-visiond` 同时驱动两路相机（全局眼 IMX415 `1280×720` ≈ 1.4MB/帧，腕部眼 `640×480` ≈ 0.9MB/帧），`luma-braind` 需要按需抽帧送云端 VLM 及执行 **5s 全景眼安全复检**。若经 UDS 拷贝大帧将浪费 CPU 与总线带宽，因此采用混合零拷贝架构：**UDS 仅传 16B `FrameRef{slot_id, seq, timestamp_ms}`，像素本身存放于 POSIX 共享内存（`shm_open` + `mmap`）**。

---

## 二、核心架构决策与权衡

### 2.1 双摄独立分池（拒绝双摄混用单池）

- **决策**：全局眼与腕部眼各自建立独立 4 槽环形池（如 `/luma_shm_global`、`/luma_shm_wrist`），而非共用 1 个 4 槽池。
- **原因**：腕部眼高频 30fps 轮转写槽时，若与低频全局眼共用 4 槽，会在 130ms 内把全局眼最新帧顶掉，直接破坏「5s 全景摄像头安全复检」；独立分池还可按各相机分辨率精准分配 `slot_capacity`，省内存且互不饿死。

### 2.2 单写者环形槽 + 奇偶 Seqlock 无锁防撕裂

- **为什么不用跨进程 `pthread_mutex`**：写者（`visiond`）若持锁时被 `SIGKILL` 杀掉，会留下永久死锁（且 `PTHREAD_MUTEX_ROBUST` 恢复逻辑复杂脆弱）。
- **无锁协议**：
  1. `ShmPoolHeader` 与 `ShmSlotHeader` 均做 **`alignas(64)` 缓存行对齐**消除多核伪共享，且编译期 `static_assert(std::atomic<uint32_t>::is_always_lock_free && std::atomic<uint64_t>::is_always_lock_free)`；
  2. 写者单线程轮转写槽：**写前 `seq` 翻奇数 + `release` 屏障 → 写 `FrameMeta` 与像素 → `release` 屏障 + `seq` 翻偶数 → 单 64-bit `latest_packed` 原子打包发布 `(slot_id << 32) | even_seq`**（彻底消除 `latest_slot` 与 `latest_seq` 读撕裂）；
  3. 读者三步法：**读前 `s1 = load(acquire)`（奇数或不等于 `ref.seq` 立刻返 `kStaleFrame`）→ 校验 `data_bytes <= slot_capacity` 后拷贝像素 → `acquire` 屏障 + `s2 = load(acquire)`（`s1 != s2` 丢弃脏数据返 `kStaleFrame`）**。

### 2.3 硬件 MMU 权限隔离与故障自愈

- **只读硬保护**：写者 `O_CREAT | O_EXCL | O_RDWR` + `PROT_READ | PROT_WRITE`；读者强制 `O_RDONLY` + `PROT_READ`，从硬件 MMU 层面杜绝读者野指针污染帧池。
- **写者死于奇数态零死循环**：读者永不无限自旋，`readFrame()` 遇奇数立即返回 `kStaleFrame`，`readLatest()` 严格有界重试（默认最多 3 次）。
- **重启防 `SIGBUS`**：写者重启调用 `create()` 时先 `shm_unlink` 旧名称再建新 inode——依托 Linux inode 引用计数，旧读者继续安全读旧映射不会触发 `SIGBUS`，新附着读者直连干净新池。
