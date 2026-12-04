# ADR-V2-001：V2 四进程隔离拓扑与 `SkillRegistry` 多技能仲裁架构

- **状态**：已拍板定稿（2026-12-03）
- **决策主笔**：项目架构师（用户）与 AI 架构评审协同定稿
- **前置基线**：V1 封版提交 `e21df89`（单进程 `InProcApp` + 场景一伴读全链路真机闭环）

---

## 一、背景与 V1 架构瓶颈

V1 完成了场景一（床头暗光伴读）的端到端真机闭环，但在向 V2 演进（新增「合书后主动寻人交互：刷手机俏皮凝视提醒 + 离席静默休眠」以及多进程故障隔离）时暴露出三个结构性瓶颈：

1. **单技能硬编码耦合**：`InProcApp` 直接持有单一的 `ReadingAssistSM`。若直接 `if/else` 叠加新技能，机械臂与台灯将出现多主抢权。
2. **故障域未隔离**：相机/NPU、音频、决策与控臂同进程运行，视觉驱动（GStreamer/OpenCV）异常或 OOM 会连带拖垮控臂安全与语音急停。
3. **跨技能衔接与打断退场语义缺失**：若技能间彼此直接调用或被打断时一刀切发 `kHome`，将导致高耦合、机械臂抢占抽搐甚至碰撞熔断后盲目回位的安全隐患。

---

## 二、核心架构决策

### 2.1 四进程物理隔离拓扑（选定独立 `luma-audiod`）

| 进程 | 职责边界 | 保活与安全定位 |
|---|---|---|
| **`luma-motiond`** | NexArm 舵机执行 + **LCUS-1 台灯继电器** + `SafetyGuard` L3 终极门禁 + 内置 UDS Hub + 500ms 看门狗 | **最高保活（`OOMScoreAdjust=-500`）**：上层任意进程崩溃后 500ms 内安全停臂熄灯 |
| **`luma-visiond`** | 腕部 UVC + 全局 IMX415 双摄采集 + RKNN 双核推理（Core 0/1）+ POSIX `ShmFramePool` 写者 | 视觉异常可独立重启，不波及控臂与语音 |
| **`luma-audiod`** | 离线 `sherpa-onnx` KWS 唤醒/急停 + 离线 TTS 异步播报 + 进程内零延迟半双工防自激门控 | 独立于视觉故障域：即使 `visiond` 崩溃，语音喊停与播报仍可用；与 `visiond` 共享 RK3588 `i2c-7` 时通过内核 `flock` 互斥保护 |
| **`luma-braind`** | `SkillRegistry` 多技能仲裁器 + `AgentHarness` 异步云端 VLM 护栏 + `ShmFramePool` 只读抽帧读者 | 专注确定性决策与慢思考认知，零硬件 IO |

### 2.2 技能两层抽象与事件解耦（遵循开闭原则 OCP）

- **顶层互斥技能（`ISkill`）**：注册于 `SkillRegistry`，竞争机械臂与台灯唯一控制权（如 `ReadingAssistSkill`、`PostReadingCuriositySkill`）。
- **底层共享原语（Primitives / Helpers）**：如 `GlobalHandEyeMapper`、`PersonSearchPlanner`、`SafetyGuard`，**不持有机械臂所有权**，供任意顶层 Skill 组合复用。
- **事件驱动交棒**：技能间**严禁互相直接调用**。`ReadingAssistSkill` 自然合书退场时仅发出客观领域事件 `SkillDomainEvent::kReadingSessionEnded`，由 `SkillRegistry` 广播给空闲技能，按优先级择优激活（例如激活 `PostReadingCuriositySkill`），新增未来技能无需修改已有技能代码。

### 2.3 优先级阶梯与分级退场（`PreemptReason`）

优先级严格排序：**`SafetyFault (100) > VoiceStop (90) > VoiceWake (80) > ReadingAssist (60) > PostReadingCuriosity (40)`**。

| `PreemptReason` | 软件清理（必做） | 物理动作边界 |
|---|---|---|
| `kPreemptedByHigherSkill`（高优接棒） | 递增纪元作废在途 VLM、停追踪（`kTrackBookStop`） | **平滑交接，禁止发 `kHome`**（消除先缩回再伸出的抽搐） |
| `kUserStop`（用户喊停/关灯） | 同上 | 停追踪 + 关灯 + 优雅 `kHome` 停泊 |
| `kSafetyFault`（物理熔断） | 同上 | 停追踪 + **`kStop` 原地锁死（绝对禁止 `kHome`）** |

### 2.4 并发模型：外层多线程 IO/AI + 内核单线程零锁 Actor

- 相机采集、NPU 推理、KWS、TTS、云端 VLM、机械臂串口各自运行在独立线程/进程中，互不阻塞；
- `SkillRegistry` 与全部 `ISkill` 实例由单线程事件泵独占（内部 **0 互斥锁**），搭配**高优插队队列**（`SafetyEvent` 与 `VoiceStop` 优先于普通视觉帧出队），兼得 `< 0.1ms` 打断响应与 100% 确定性时序（彻底杜绝 AB-BA 死锁与 TOCTOU 幽灵指令）。

---

## 三、不可违背的系统不变量（Invariants）

以下 3 条铁律直接落地为 `tests/skills/test_skill_registry.cpp` 自动化门禁断言：

1. **唯一方向盘铁律**：任意时刻，处于 `Active` 并持有机械臂/台灯控制权的顶层 `ISkill` **至多只有 1 个**。
2. **物理熔断绝对最高铁律**：`SafetyEvent (severity >= 2)` 优先级（`100`）凌驾于一切语音唤醒与业务技能之上；触发瞬间立刻夺权并原地 `kStop`，**严禁**下发 `kHome` 或响应普通唤醒；等待期（默认 `5s`）满后**绝不盲目 `kHome`**，仅抛出 `kSafetyReviewRequested` 交由 Brain 结合全景摄像头（IMX415）复检现场安全（低置信度/离线默认 fail-safe 保持静止），仅在 Brain 显式确认 `onSafetyCleared()` 或用户语音 `kResume` 后才解除熔断并安全归位。
3. **无幽灵指令铁律（含防 ABA 穿透）**：任何技能被抢占、喊停、熔断或**自然退出**后，其旧 `request_epoch` 与未完成 `cmd_seq` 映射立即失效；即使同一技能对象稍后重激活（ABA 场景），上一轮迟到的旧 VLM 回包与旧 `CmdAck` 也必须 **100% 静默丢弃**。

---

## 四、V2 演进分期落地计划

1. **Stage 2.1（当前）**：落地 `ISkill`、`SkillRegistry`、`ReadingAssistSkill` 适配器与 `InProcApp` 高优队列接入，100% 兼容 V1 全部单测并新增 `test_skill_registry` 与 `InProcApp` 多技能集成测试。
2. **Stage 2.2**：落地 `UdsMessageBus`（`AF_UNIX` + `epoll` + `EPOLLRDHUP` 断链感知 + 分级背压）。
3. **Stage 2.3**：落地 `ShmFramePool`（POSIX 4 槽无锁 Seqlock + `PROT_READ` 只读隔离）与四进程 `systemd` 拆分部署。
4. **Stage 2.4**：无侵入挂载 `PostReadingCuriositySkill`（合书后主动寻人：刷手机凝视提醒 `4A` + 离席静默回位 `4C`）。
