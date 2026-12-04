# ADR-V2-002：Stage 2.2 `UdsMessageBus` 跨进程小消息总线架构决策

- **状态**：已拍板实现与验收（2026-12-04）
- **决策主笔**：项目架构师（用户）主导定稿
- **前置基线**：[ADR-V2-001-skill-registry.md](ADR-V2-001-skill-registry.md)

---

## 一、背景与架构定位

在 V2 四进程物理隔离拓扑（`luma-motiond` / `luma-visiond` / `luma-audiod` / `luma-braind`）中，需要一条统一的跨进程小消息总线承载 ≤ 256B 的控制指令、状态反馈、语音事件与保活心跳；同时抽象出统一 `IMessageBus` 契约，保证 `--mode=inproc` 与 `--mode=multiprocess` 无感切换。

---

## 二、核心架构决策与权衡

### 2.1 混合 IPC 路线：UDS 传控制/小消息 + SHM 传大图像帧（Stage 2.3）

- **为何不纯 SHM 一把梭**：共享内存仅提供裸内存块，缺少内核级事件唤醒（否则需轮询或额外配 `eventfd`/`futex`）、缺少进程 `SIGKILL` 瞬时断链感知，且跨进程持锁崩溃存在死锁/半写风险。
- **混合架构收益**：Control Plane 与 ≤ 256B 控制/状态小包复用 Linux `AF_UNIX` UDS（1 次 `epoll_wait` 同时完成唤醒与收包、内核担保 `< 1ms` `EPOLLRDHUP` 断链、天然进程内存隔离）；720p/1080p 双摄大帧留在 Stage 2.3 `ShmFramePool` 单写者 + 只读 `PROT_READ` 无锁 Seqlock 零拷贝通道。

### 2.2 星型 Hub 内置 `luma-motiond` + 新增音频 Topic

- **`luma-motiond` 任唯一 Hub**：代码最简、依赖最少、保活最高（`OOMScoreAdjust=-500`）。任意上层进程崩溃不拖垮总线，且控臂/防撞核心路径均为 1 跳直达。
- **补齐音频域契约**（`include/luma/core/types.hpp`）：新增 `ProcessId::kAudiod`、`TopicId::kAudioVoiceEvent`（`AudioVoiceEventMsg`，高优 FIFO）与 `TopicId::kAudioTtsCmd`（`AudioTtsCmdMsg`，高优 FIFO）。

### 2.3 `AF_UNIX + SOCK_STREAM` + 16 字节定长二进制帧头

- **选 `SOCK_STREAM` 而非 `SOCK_SEQPACKET`**：本机速率差异极小，但 `SOCK_STREAM` + 显式长度帧解析通用性更强，将来若跨设备迁往 TCP 无需重写协议与解析器。
- **16B 线上帧头（`UdsFrameHeader`）**：`magic(0x4C55)` + `version(1)` + `frame_type(Hello/Subscribe/Unsubscribe/Publish/Ping)` + `topic_id` + `priority` + `sender_proc` + `flags` + `payload_len(<=1024)` + `reserved` + `seq(帧序号)`；OS 真实 `sender_pid` 随建连 `kHello` 载荷上报，用于区分同模块重启前后的新老实例。
- **严格校验**：`UdsStreamParser` 一旦检测到非法 `magic`/`version`/`frame_type`/超长 `payload_len`，立刻返回 `kProtocolError` 踢断异常对端。

### 2.4 防 Bufferbloat 与慢消费者隔离：小 `SO_SNDBUF` + 表驱动策略 + 三区发送队列

- **核心矛盾**：内核 socket 缓冲是不可撤回的 FIFO 盲管子，若默认几百 KB 缓冲塞满旧状态帧，紧急 `SafetyEvent`/`VoiceStop` 将被活活堵死；同时若 Hub 轻信客户端帧头优先级，写坏的高频节点可能伪造 `kHigh` 导致健康消费者被误踢。
- **架构机制**：
  1. **表驱动唯一策略真相源（`kTopicPolicyTable` / `lookupTopicPolicy()`）**：集中声明每个 `TopicId` 的优先级与 Drop-Oldest 策略，Hub 转发时强制查表裁决，绝不盲信发件人帧头；
  2. 故意压小内核 `SO_SNDBUF`（默认 `16KB`），把积压留在可控用户态（代价：突发大量小包更早触发 `EAGAIN`，且严禁往 UDS 塞大图像帧；在 ≤ 256B 小包场景下收益远大于代价）；
  3. 每连接维护三区 `UdsTxQueue`：**① `partial_buf_`**（先发完已出半截的流字节，严禁半帧插队破坏 `SOCK_STREAM` 边界）→ **② `high_prio_queue_`**（`SafetyEvent`/`VoiceEvent`/`SkillCmd`/`CmdAck`/`TtsCmd` 及控制帧严格 FIFO 抢发）→ **③ `normal_latest_`**（高频状态按 `TopicId` 仅留最新 1 帧，新顶旧）；
  4. 慢消费者高优队列溢出（`kQueueFull`）时由 Hub 主动踢断，零阻塞其他健康进程并触发断链回调。

### 2.5 双层断链感知与客户端安全自愈

- **毫秒级进程崩溃感知**：`epoll` 注册 `EPOLLRDHUP | EPOLLHUP | EPOLLERR`，进程 `SIGKILL` 崩溃 `< 1ms` 触发 `onPeerDisconnected`（锁外回调，遵循 `CS-002`）；
- **假死兜底**：配合 10Hz `kSysHeartbeat` 与 `motiond` 500ms 看门狗覆盖死锁不退出的场景；
- **断线清空旧指令 + 订阅无感重放**：机器人指令强时效，断线期间 `publish()` 返回 `kNotConnected`，且断链与重连瞬间强制 `tx_queue.clear()` 彻底清空陈旧指令杜绝幽灵回放；仅自动重放 `kHello` 与本地 `topic_refcounts` 的全部 `kSubscribe`（退订句柄持 `weak_ptr` 防 UAF）。
