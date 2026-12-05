# Luma C++17 实时系统编码原则与工程标准

> **维护原则**：本文档不是从网上抄来的教条清单，而是伴随 `luma-arm` 编码、Code Review 与实机排障**持续生长的活规范**。每遇到一条真实工程坑点或性能优化，统一按 `CS-NNN` 编号沉淀，标明**正反例、底层原因与权衡代价**。

---

## 规范总览索引

| 编号 | 类别 | 核心原则一句话 | 首次沉淀场景 |
|---|---|---|---|
| `CS-001` | 实时性与并发 | **持锁临界区内严禁触发堆内存分配（`malloc`/`reserve` 锁外预留）** | `HistoryRingBuffer::snapshot()` Review |
| `CS-002` | 并发防死锁 | **严禁在持锁状态下调用外部用户回调（快照拷贝后立刻解锁派发）** | `InProcEventBus::publish()` 设计 |
| `CS-003` | 资源与生命周期 | **跨对象引用防悬垂：`Subscription` 等句柄强制 Move-Only RAII + `weak_ptr`** | `InProcEventBus` 生命周期倒置防 UAF |
| `CS-004` | 时间与可靠性 | **所有超时、心跳与 TTL 判定强制使用单调时钟 `steady_clock`，禁用挂钟** | `types.hpp` (`steadyNowMs`) 防 NTP 跳变 |
| `CS-005` | 契约与编译门禁 | **跨进程 DTO 强制 `static_assert(trivially_copyable)`；全量开启 ASan/TSan 零警告** | `types.hpp` 与 CI 三矩阵构建 |
| `CS-006` | 移动语义与热路径 | **严禁对仍需保留的共享容器误用 `std::move`；热路径读多写少去拷贝改用 COW 快照** | `InProcEventBus::publish()` 实踩排障 |
| `CS-007` | 视觉管线与硬件 I/O | **采集/控制解耦防旧帧过冲；旁路推流锁外编码+`MSG_NOSIGNAL`；串口容忍 MCU 复位窗** | Day 3 RKNPU + `/dev/video81` + `MjpegStreamServer` 联调 |
| `CS-008` | 外设 HAL 与传感预热 | **串口全标准波特率映射 + 开关执行器幂等去重 + MIPI 3A 有界预热丢帧 + 伺服极性真机闭环标定** | Day 5 LCUS-1 继电器 + IMX415 + 俯拍伺服真机收口 |
| `CS-009` | 全双工音频与半双工门控 | **ALSA 采放状态机自恢复 + 硬件路由 `snd_ctl` 自保持 + 持续排空型半双工静音门控与 KWS 流全量重置** | Stage 3 离线 `sherpa-onnx` KWS 唤醒/打断与防自激联调 |
| `CS-010` | 多进程看门狗与零拷贝韧性 | **看门狗故障域分级 + `active_fd` 防错杀 + SHM `writer_pid` 双保险重挂 + 跨进程 `flock` 防 `SIGKILL` 死锁 + `posix_spawn` 测多进程** | Stage 2.5 四进程拆分与 `kill -9`/`SIGSTOP` 实证 |

---

## 详细条款

### `CS-001`｜持锁临界区内严禁触发堆内存分配（缩小锁粒度 + 锁外预分配）

- **背景与痛点**：在 50Hz 控臂线程高频写入、辅助线程按需读取的场景下，如果在持有 `std::mutex` 的临界区内调用可能触发 `malloc` / `realloc` 的操作（如 `std::vector::reserve(count_)`、`std::string` 拼接、格式化日志落盘），一旦撞上 glibc arena 堆锁竞争或内核缺页中断，持锁时间会出现几十微秒到毫秒级毛刺，直接拖慢实时写入线程。
- **反例（锁内隐式堆分配）**：
  ```cpp
  void snapshot(std::vector<T>& out) const {
      std::lock_guard<std::mutex> lock(mutex_);
      out.clear();
      out.reserve(count_);  // ❌ 持锁期间可能触发 malloc/realloc
      ...
  }
  ```
- **正例（编译期上界锁外预留，锁内纯内存拷贝）**：
  ```cpp
  void snapshot(std::vector<T>& out) const {
      out.clear();
      out.reserve(Capacity);  // ✅ 锁外一次性预留编译期上界，保证后续 push_back 零分配

      std::lock_guard<std::mutex> lock(mutex_);
      const std::size_t start = (count_ == Capacity) ? head_ : 0;
      for (std::size_t i = 0; i < count_; ++i) {
          out.push_back(buf_[(start + i) % Capacity]);
      }
  }
  ```
- **权衡代价与适用边界**：当容器尚未存满（`count_ < Capacity`）时会多预留一小块闲置容量；仅适用于 `Capacity` 有明确小上界（如黑匣子 500 帧 ≈ 40KB）的定长缓冲区。若 `Capacity` 极大（如 GB 级），应改为调用方复用预分配缓冲或分块拷贝。

---

### `CS-002`｜严禁在持锁状态下调用外部回调（快照解锁派发）

- **背景与痛点**：在事件总线/观察者模式中，若 `publish()` 抱着 `mutex_` 直接遍历并调用订阅者回调，一旦回调代码内部反手调用 `unsubscribe()`、`subscribe()` 或嵌套 `publish()`，轻则 `std::mutex` 同线程重入直接死锁，重则修改容器导致迭代器失效崩溃。
- **标准写法**：利用 C++ RAII 独立花括号作用域 `{ std::lock_guard lock(mutex_); snapshot = list; }` 仅持锁拷贝轻量 `shared_ptr` 快照，出括号立即解锁，在锁外检查原子存活位后再调用回调。
- **权衡代价**：每次派发多了一次极短的 `vector<shared_ptr>` 拷贝开销，换取 100% 免疫回调重入死锁与迭代器失效。

---

### `CS-003`｜资源句柄强制 Move-Only RAII，反向弱引用防生命周期倒置

- **标准规则**：所有独占资源句柄（订阅句柄 `Subscription`、文件描述符、串口句柄、共享内存映射）必须显式 `= delete` 拷贝构造与拷贝赋值，仅开放移动语义；移动赋值运算符必须满足「防自赋值 → 先 `reset()` 释放旧资源 → 转移所有权 → 源句柄置空」。
- **生命周期倒置防护**：若子句柄可能比宿主对象（如 `InProcEventBus`）晚析构，子句柄绝不持裸指针，必须持 `std::weak_ptr<Impl>`，析构/退订时先 `.lock()` 判活，杜绝 Use-After-Free。

---

### `CS-004`｜全系统禁用挂钟（`system_clock`）做超时与心跳判定

- **标准规则**：心跳看门狗（`500ms` 熔断）、命令有效期 TTL、耗时打点一律基于 `std::chrono::steady_clock`（封装为 `luma::core::SteadyMs`），防止设备开机 Wi-Fi 联网 NTP 校时回拨/前跳触发假熔断急停。挂钟仅允许用于日志人类可读展示。

---

### `CS-005`｜跨进程契约编译期自检 + Sanitizer 零警告门禁

- **标准规则**：
  1. 跨进程共享的 POD DTO 必须附带 `static_assert(std::is_trivially_copyable_v<T>)` 及关键尺寸上限断言，把协议破坏拦截在编译期；
  2. 所有代码默认开启 `-Wall -Wextra -Wpedantic -Wshadow -Wconversion` 零警告；
  3. 每次合并前必须同时通过 **ASan + UBSan** 与 **TSan** 并发检测（见 [.github/workflows/ci.yml](../.github/workflows/ci.yml)）。

---

### `CS-006`｜严禁对仍需保留的共享容器误用 `std::move`；热路径去拷贝应改用 COW 不可变快照

- **背景与实踩坑点**：`std::move` 不是“更快的拷贝”，而是将源容器底层内存所有权直接搬空（moved-from 状态）。在 `InProcEventBus::publish()` 中若误写 `snapshot = std::move(it->second);`，第一次发布虽能送达，但会瞬间把总线路由表掏空成 `0`，导致后续所有发布丢失。
- **正确演进路径**：
  1. **常规版**：锁内拷贝 `snapshot = it->second;`（保证路由表完整）；
  2. **高并发零分配进阶版（COW）**：若读（`publish`）远多于写（`subscribe/unsubscribe`）且需消除锁内 `vector` 堆分配，应将表项升级为 `std::shared_ptr<const std::vector<...>>`——冷路径写时复制替换指针（旧表在锁外析构释放），热路径锁内仅做 O(1) `shared_ptr` 拷贝。
- **权衡代价**：COW 会略微增加冷路径 `subscribe/unsubscribe` 的一次数组拷贝成本，换取高频热路径 0 `malloc`、锁持有时间降至纳秒级。

---

### `CS-007`｜视觉管线与硬件 I/O 零滞后原则（防旧帧过冲、推流断连与串口复位超时）

- **背景与实踩痛点**：
  1. 在 `luma_servo_demo` 单线程同步原型中，V4L2 驱动默认环形队列缓存 4 帧历史图像，叠加发送指令后的 `sleep(450ms)`，导致控制系统消费 0.5 秒前的过期偏差并连续向同方向积分，机械臂明显卡顿与过冲；
  2. 浏览器随时刷新或断开实时 MJPEG HTTP 流，若未屏蔽 `SIGPIPE`，`send()` 会直接杀死整条守护进程；JPEG 编码若放进锁内也会拖慢采集与推理热路径；
  3. CH340 USB 转串口打开时的 DTR/RTS 电平跳变可能触发下游 ESP32 约 1~2 秒冷复位窗口，单次 `open()` 后立即首包握手会误报超时。
- **标准写法**：
  1. 正式编排层必须将抓帧线程与推理/控制线程解耦，采用 `Drop-Oldest` 仅保留最新帧并显式约束驱动缓冲数（`CAP_PROP_BUFFERSIZE=1`），禁止控制环在读取前同步阻塞 `sleep`；
  2. 旁路图传（如 [MjpegStreamServer](../src/perception/mjpeg_stream_server.cpp)）在锁外完成 `cv::imencode`，持锁仅交换指针/序列号，所有 Socket 发送强制带 `MSG_NOSIGNAL`；
  3. 硬件连接建立后对首帧只读查询做基于 `steady_clock` 的有限次退避重试，区分“复位中”与真实断链。
- **权衡代价**：抓帧 `Drop-Oldest` 会主动丢弃来不及处理的中间帧，换取控制闭环始终使用最低延迟的当前物理世界观测。

---

### `CS-008`｜异构外设 HAL 完备性、执行器幂等去重与 ISP 相机有界预热

- **背景与实踩痛点**：
  1. 同一嵌入式主机往往同时挂载高速控制总线（`1Mbps` 机械臂）与低速外设（`9600bps` USB 继电器/传感器），若 `PosixSerialTransport` 仅覆盖高速波特率，会在上板联调期才暴露 `kInvalidArg`；
  2. 继电器类离散开关若每拍状态机刷新都重发开关字节，会造成无谓串口写开销与机械触点抖动风险，而冷启动又必须强制同步一次已知初始态；
  3. 带独立 ISP 3A 守护进程（如 `rkaiq_3A_server`）的 MIPI 相机冷启动前 ~20~25 帧处于自动曝光未收敛窗口，直接送入检测器或状态机会产出黑帧误判；
  4. 视觉伺服极性（`x_sign`/`y_sign`）与相机安装姿态强耦合，未在真机目标姿态下做端到端闭环验证极易出现正反馈发散（朝目标反方向跑偏）。
- **标准写法**：
  1. 串口传输层完整映射标准 POSIX 波特率（`9600` 至 `1500000`），并明确区分参数非法（`kInvalidArg`）与设备打开失败（`kIoError`），纳入离线单测覆盖；
  2. 离散执行器（如 [LcusRelayLight](../src/hal/lcus_relay_light.cpp)）内部维护 `has_state_`/`is_on_` 状态缓存自动去重，同时保留 `force=true` 供启动归零（如 `initial=OFF`）使用；
  3. MIPI/GStreamer 相机打开后执行受帧数与 `steady_clock` 双重上限约束的预热丢帧（如最多 25 帧 / `1500ms`），避免启动死等同时确保送入感知环的首帧已曝光收敛；
  4. 任何外设姿态变更后必须留存启动前/收敛后对照快照，核验误差单调收敛而非发散，再固化默认极性参数。
- **权衡代价**：MIPI 相机启动增加约 `0.8s` 冷启动预热耗时，换取首帧即达标曝光与状态机零冷启动误触发。

---

### `CS-009`｜ALSA 全双工状态机自恢复、驱动开关自保持与持续排空型半双工门控

- **背景与实踩痛点**：
  1. ALSA 录音句柄 `snd_pcm_prepare()` 后处于 `SND_PCM_STATE_PREPARED`，直接 `snd_pcm_wait()` 会持续超时；播音句柄 `snd_pcm_drain()` 后退回 `SND_PCM_STATE_SETUP`，若未重新 `prepare` 而直接 `snd_pcm_writei()` 会返回 `-EBADFD`；
  2. 嵌入式 Codec 驱动（如 Rockchip ES8388 DAPM）常在流排空或关闭时自动复位寄存器或混音器开关（`0x17` 变回 `0x1c`、`'spk switch'` 翻回 `off`），靠启动前一次性 `amixer` 脚本极易在第二句播报时静默失效；
  3. 当麦克风紧邻扬声器时，播报期的近场回声会触发语音自激；但若采用“播音期间暂停 `readFrames()`”的朴素做法，20ms 声卡硬件环会瞬间溢出 XRUN 并在恢复瞬间喷出过期回声碎片；若通过 `perception` 直接 `#include <luma/execution/*>` 查 TTS 状态，又会破坏 `ADR-008` 单向无环依赖。
- **标准写法**：
  1. `AlsaAudioDevice`（[alsa_audio_device.cpp](../src/hal/alsa_audio_device.cpp)）在 `readFrames()` 对 `PREPARED` 态主动调 `snd_pcm_start()`，在 `writeFrames()` 对 `SETUP` / `-EBADFD` / `-EPIPE` 自动重 `prepare` 并同步执行 I2C 校准与 `snd_ctl` 开关自保持；
  2. 半双工门控遵循**依赖倒置**（`perception` 通过 `AudioFrontEnd::setMuteGate(MuteGateFn)` 注入判活谓词，零反向依赖 `execution`）；
  3. 门控期间录音线程**必须继续全速 `readFrames()` 排空硬件环**，仅在软件侧丢弃样本并跳过 KWS 推理；且在门控进入和退出（含 `300ms` 尾音消散冷却窗）两次边沿均执行 KWS 流完整重建复位（`reset()`），同时在冷却结束后继续执行一轮短启动窗或清零特征缓存。
- **权衡代价**：播音期间与播后 `300ms` 冷却窗内无法通过常规唤醒词打断，属于物理单工/近场防自激的明确权衡（需要播中强制打断时必须额外引入硬件/软件 AEC 回声消除模块）。

---

### `CS-010`｜多进程看门狗故障域分级、`active_fd` 防错杀、SHM 自愈重挂与跨进程 `flock`

- **背景与实踩痛点**：
  1. **一刀切看门狗误伤体验**：若把不同职责的进程统一看门狗处理，语音进程 `luma-audiod` 崩溃会把正在看书的台灯直接灭掉；而 `luma-braind` 崩溃重连后若不锁存要求显式恢复，旧连接残留语义或重连瞬间状态错位极易触发误动作；
  2. **快速重启新旧 `fd` 断链竞争**：当旧进程崩溃或重启、新进程抢先建立 UDS 连接后，旧连接迟到的 `onPeerDisconnected` 回调若仅按 `ProcessId` 匹配，会错杀刚上线的新实例；
  3. **`shm_unlink` 防 `SIGBUS` 后的「旧 inode 假活」**：写者重启先 `shm_unlink` 再建新共享内存虽避免了只读读者触发 `SIGBUS`，但读者仍映射着已死的旧 inode，若无重挂机制会静默读不到新帧；
  4. **共享总线跨进程竞态与 TSan 多进程禁忌**：`std::mutex` 无法跨进程保护 `/dev/i2c-7`；而测试代码若在已起监听线程后再 `fork()`，在 `ThreadSanitizer` 下极易产生死锁或未定义行为。
- **标准写法**：
  1. **故障域分级 + 显式解栓 + `active_fd` 校验**（[MotionWatchdog](../include/luma/app/motion_watchdog.hpp)）：仅监控曾经上线过的角色（冷启动宽限）；按 `active_fd` 校验断链事件防旧实例迟到错杀；`braind` 故障停臂熄灯并锁存（重连后须显式 `kHome`/`kStop` 解栓），`visiond` 故障停伺服但**保灯不断**，`audiod` 故障仅静默降级；
  2. **零改动协议头的 SHM 双保险重挂**（[ShmFramePool::peekWriterPid](../include/luma/core/shm_frame_pool.hpp) + [BrainDaemon](../src/app/daemon_nodes.cpp)）：在 `HeartbeatMsg(kInit / seq 回退)` 时主动窥探 `writer_pid` 变化并重挂，同时在读帧返回 `kStaleFrame` 或 `keyframe.seq` 回退时被动触发重挂重试；
  3. **内核自动释放的跨进程 `flock` 锁**（[I2cBusLock](../include/luma/hal/i2c_bus_lock.hpp)）：用 `flock(LOCK_EX | LOCK_NB)` 限时串行保护共享 `/dev/i2c-7`，持锁进程被 `kill -9` 时内核自动关闭 fd 释放锁，零死锁风险；
  4. **多线程测试驱动严禁 `fork()`**：多进程故障注入测试（[test_multiprocess_watchdog.cpp](../tests/app/test_multiprocess_watchdog.cpp)）统一使用 `posix_spawn` 拉起独立二进制，完美兼容 `TSan`/`ASan+UBSan`。
- **权衡代价**：`braind` 锁存与 SHM 重挂会带来极短暂的重启握手与丢帧窗口（毫秒级），换取物理防错杀确定性与跨进程故障彻底隔离。
