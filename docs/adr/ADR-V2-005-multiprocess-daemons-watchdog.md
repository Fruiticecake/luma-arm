# ADR-V2-005：Stage 2.5 四进程守护拆分、故障域分级看门狗与 SHM 自愈重挂

- **状态**：已拍板实现与全矩阵验收（2026-12-05）
- **决策主笔**：项目架构师（用户）主导拍板（`1B + 2A + 3A`）
- **前置基线**：`c88b0d2`（Stage 2.1–2.4 全量 18/18 通过）

---

## 一、背景与需解决的三类工程边界问题

在完成 `SkillRegistry`（Stage 2.1）、`UdsMessageBus`（Stage 2.2）与 `ShmFramePool`（Stage 2.3）后，若真正拆出四个独立 OS 守护进程（`luma-motiond` / `luma-visiond` / `luma-audiod` / `luma-braind`），会立即暴露三个跨进程工程边界问题：

1. **看门狗动作语义冲突**：不同进程崩溃对用户安全与体验影响完全不同，不能一刀切灭灯也不能盲目放行重启后的旧指令。
2. **控制/音频指令归属与共享总线竞争**：V1 的 `SkillAction::kSpeakText` 混在 `SkillCmdMsg` 中，若经 `motiond` 中转会让最高保活底盘承担音频路由；同时 RK3588 上 `audiod` 与 `visiond` 共享 `/dev/i2c-7`，进程内 `std::mutex` 失效；且无硬件的 CI 环境需要跑通真实 `kill -9`。
3. **写者崩溃重启后的 SHM「旧 inode 假活」**：`ShmFramePool::create()` 为避免 `SIGBUS` 会先 `shm_unlink` 再建新 inode，导致 `braind` 若不主动/被动重挂，会一直读取已死旧映射的陈旧帧。

---

## 二、核心架构决策（`1B + 2A + 3A`）

### 2.1 方案 `1B`：故障域分级看门狗 + 显式恢复解栓（[motion_watchdog.hpp](../../include/luma/app/motion_watchdog.hpp)）

| 进程 | `EPOLLRDHUP` 断链 / 500ms 心跳超时动作 | `SafetyEvent` 级别 | 恢复策略 |
|---|---|---|---|
| **`luma-braind`** | 立即 `kStop` 停臂 + 停追踪 + **熄灭台灯** + **锁存 `brain_fault_latched`** | `severity=2`（Critical） | 锁存期间拒绝普通 `kMovePose`/`kSetLightPwm`/`kTrackBookStart`；重连后须收到显式 `kHome` 或 `kStop` 才解栓 |
| **`luma-visiond`** | 立即停追踪 + 原地 `kStop`，**严格保持当前台灯亮度不断灯** | `severity=2`（Critical） | `visiond` 重连恢复心跳后自动解除降级 |
| **`luma-audiod`** | 仅记录静默降级，**不停臂、不停追踪、不熄灯** | `severity=1`（Warn） | `audiod` 重连后自动解除降级 |

**两条关键并发边界防护**：
- **冷启动宽限**：仅对曾经成功建连（`ever_connected == true`）的角色启用超时裁决，消除开机前 500ms 误熔断；
- **快速重启防错杀**：`MotionWatchdog` 按连接 `active_fd` 追踪每个角色（配合 `UdsHelloPayload::sender_pid`），若新进程已抢先建连替换 `active_fd`，旧连接的迟到断链回调被静默忽略。

### 2.2 方案 `2A`：控制/音频出口分流 + `--mock` 双模四进程 + 跨进程 `flock`

- **`braind` 出口分流**：`SkillRegistry` 产出的 `kSpeakText` 直接在 `braind` 侧翻译为 `AudioTtsCmdMsg` 发往 `TopicId::kAudioTtsCmd` 直达 `audiod`；`kStop`/`kEmergencyTorqueOff` 发 `kMotionSkillCmd` 的同时向 `kAudioTtsCmd` 补发 `cancel_current=1` 打断正在播放的语音。`luma-motiond` 显式拒绝 `kSpeakText`（`kNotSupported`），保持最高保活安全底盘零音频耦合。
- **双模四进程可执行文件**：[daemons/](../../daemons) 下落地 `luma-motiond`、`luma-visiond`、`luma-audiod`、`luma-braind`，均内置 `--mock` 无硬件后端，使 WSL 与 GitHub Actions 三矩阵可直接用 `posix_spawn` 拉起 4 个真实 OS 进程并执行 `SIGKILL` / `SIGSTOP` 验收。
- **跨进程 `/dev/i2c-7` 互斥锁（[i2c_bus_lock.hpp](../../include/luma/hal/i2c_bus_lock.hpp)）**：`I2cBusLock` 基于 `flock(LOCK_EX | LOCK_NB)` 实现 RAII 保护并接入 [alsa_audio_device.cpp](../../src/hal/alsa_audio_device.cpp)；持锁进程即使被 `kill -9`，Linux 内核也会在关闭 fd 时自动释放锁，彻底免疫跨进程死锁。

### 2.3 方案 `3A`：零改动协议头的 SHM 新 inode 自愈 + `systemd` 模板

- **零字节改动复用现有协议头**：直接复用 `ShmPoolHeader::writer_pid`（[shm_frame_pool.hpp](../../include/luma/core/shm_frame_pool.hpp)）与 `HeartbeatMsg` 的 `ProcessState::kInit` / `seq` 重排语义，新增 `ShmFramePool::writerPid()` 与 `ShmFramePool::peekWriterPid()`。
- **主动 + 被动双保险自愈**：`braind` 在收到 `kVisiond` 的 `kInit` 心跳或 `seq` 回退时主动核对并重挂新 inode；同时在读帧遇到 `keyframe.seq` 回退或 `kStaleFrame` 时触发被动重挂重试。
- **`systemd` 单元模板**：在 [deploy/systemd/](../../deploy/systemd) 交付 4 份 `.service` 与 `luma.target`（含 `luma-motiond.service` `OOMScoreAdjust=-500`）。

---

## 三、WSL 三矩阵与真实四进程 `kill -9` / `SIGSTOP` 实测结果

- **测试套件**：`tests/app/test_motion_watchdog.cpp`（`W01`–`W07`）+ `tests/app/test_multiprocess_watchdog.cpp`（`MP01`–`MP05`，`posix_spawn` 真拉起 4 进程）。
- **WSL 全矩阵验收（20/20 PASSED，0 编译警告，0 Sanitizer 报错）**：
  - `Release`: **20/20 PASSED**（`5.90s`）
  - `Debug ASan+UBSan`: **20/20 PASSED**（`9.41s`）
  - `Debug TSan`: **20/20 PASSED**（`6.94s`）
- **实测关键时延数据（`./build_release/tests/test_multiprocess_watchdog`）**：
  - `MP02` `kill -9 luma-audiod` → `severity=1` 静默降级告警耗时 **`11 ms`**（台灯保持点亮、追踪不断）；
  - `MP03` `kill -9 luma-visiond` → 停追踪（台灯保持点亮）耗时 **`10 ms`**，重启新 `visiond` 后 `braind` 自动重挂新 SHM inode（日志确认 `writer_pid=old->new`）；
  - `MP04` `kill -9 luma-braind` → `EPOLLRDHUP` 毫秒级停臂熄灯并锁存耗时 **`10 ms`**，锁存态拒绝非法开灯指令，重启 `braind` 显式握手解栓；
  - `MP05` `SIGSTOP luma-braind`（socket 不断链纯假死）→ `300 ms` 心跳看门狗触发熔断熄灯耗时 **`288 ms`**。
