# ADR-V2-004：Stage 2.4 `PostReadingCuriositySkill` 合书后主动寻人交互设计

- **状态**：已拍板实现与验收（2026-12-04）
- **决策主笔**：项目架构师（用户）主导定稿
- **前置基线**：[ADR-V2-001-skill-registry.md](ADR-V2-001-skill-registry.md)

---

## 一、产品定位与开闭原则（OCP）验证

`PostReadingCuriositySkill`（优先级 `40`）是 V2 挂载在 `SkillRegistry` 上的第二个顶层互斥技能。整个挂载过程**零修改 `ReadingAssistSkill` 与 `SkillRegistry`**，完全通过 `SkillDomainEventType::kReadingSessionEnded` 领域事件驱动交棒，验证了 V2 架构的解耦扩展能力。

---

## 二、核心交互状态机（7 态，4A + 4C）

1. **入口守门**：仅响应自然合书退场的 `kReadingSessionEnded`；用户主动语音喊停不会触发，杜绝违背用户意愿的二次打扰。
2. **`kSearchingUser`（左右 3 角度小幅巡检）**：按 `{-20°, 0°, +20°}`（严格夹紧 `ID1 <= +28°`）逐角停留 `2s` 寻人：
   - 发现人立刻停止扫描并转向人头进入 `kObservingUser`；
   - 3 个角度全扫完仍无人 → **分支 `4C`（离席静默低功耗回位）**：零语音安静 `kHome` 休眠。
3. **`kObservingUser` → `kConfirmingVlm`（60s 连续刷手机防误扰）**：
   - 仅当连续检测到 `has_person && has_phone` 满 **`60s`**（中途放下手机立即清零计时）才触发一次异步 VLM 慢思考确认，杜绝回一条消息就被吐槽的烦人体验；
   - 云端断网/超时（`5.5s`）自动降级本地规则。
4. **两段式 `4A` 俏皮提醒**：
   - **第 1 段 `kPlayfulGaze`（无声歪头凝视 `3s`）**：先经 L2 `SafetyGuard::validatePose()` + `validateAgainstHead()` 双重安全预检（若人头过近则安全降级为原地 `kGentleNudge` 绝不硬凑），歪头 `roll=+18°` 静静凝视 3 秒不说话；若用户在 3 秒内自觉放下手机，则**克制不啰嗦、直接静默收拢 `kHome`**；
   - **第 2 段 `kPlayfulRemind`**：3 秒后仍在刷手机，才发 `kSpeakText`（优先 VLM 生成台词，兜底温和俏皮本地台词），停留 `2s` 后优雅 `kHome` 退场。
5. **抢占与安全边界**：任意时刻用户重新摊开书本即被 `ReadingAssist (60)` 软抢占（不发 `kHome` 防抽搐）；遇 `kSafetyFault` 原地 `kStop` 绝不发 `kHome`。
