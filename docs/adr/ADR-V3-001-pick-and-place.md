# ADR-V3-001：V3 桌面抓取与多物体整理（Pick & Place / Desk Tidying）架构设计

- **状态**：已拍板定稿（2026-12-05）
- **决策主笔**：项目架构师（用户）拍板 `1A + 2A + 3A`
- **前置基线**：Route B checkpoint `4f8f1fc`（V2 四进程守护拆分 + `SkillRegistry` + `UdsMessageBus` + `ShmFramePool`）

---

## 一、拍板决策总览（`1A + 2A + 3A`）

| 维度 | 选定方案 | 工程理由 |
|---|---|---|
| 1. 视觉定位架构 | **`1A`：全局眼 4 点平面单应性（Homography）粗定位 + 腕眼俯拍 IBVS 精对准** | 消除纯线性近似在全局相机透视畸变下的 30~60mm 误差，同时用腕眼闭环 IBVS 吸收标定残差与机械臂重复定位偏差 |
| 2. 抓取与整理范围 | **`2A`：固定收纳区多物体归位（Desk Tidying）** | 先在确定性物理坐标与多槽位收纳区上打穿「识别 → 粗趋近 → IBVS 精对准 → 抓取 → 搬运 → 归位 → 下一件」全闭环，避免过早引入 VLM 语义规划的不确定性 |
| 3. 工程入口 | **`3A`：核心状态机写进 `PickPlaceSkill`（`ISkill`）+ 轻量 `luma_pick_demo` 调试入口** | 严守 V2 开闭原则（OCP）与严格无环 DAG；不污染已承载伴读+语音+好奇心演示的 `luma_brain_demo`，同时可零侵入挂载至 `SkillRegistry` |
| 4. 末端硬件约束 | **夹爪前端暖光灯盘保留在位** | 必须在 `PickPlaceConfig` 中内置灯盘安全净空底线（`min_lamp_safe_z_mm`）、可配置抓取俯仰角（支持俯抓/斜抓）与预抓取撤离偏置，并在真机实抓前执行只读检视 + 分步确认 |
| 5. 首批抓物靶标 | **直立圆柱形喷雾瓶（COCO `bottle`）** | 瓶身高度 12~18cm，抓取中上部自然远离桌面底线 `Z>=60mm`，规避灯盘砸桌风险，且现有 `yolov8.rknn` / `yolo11.rknn` 原生支持 COCO `bottle` |

---

## 二、严格无环 DAG 分层落位

```text
M7 core (types.hpp — 零破坏性改动，复用 ArmPose / BookOffsetMsg / SkillCmdMsg)
  ├── M6 safety (SafetyGuard — 唯一硬物理围栏，额外叠加灯盘净空底线)
  ├── M3 algo   (新增 HomographyMapper：零 OpenCV 依赖的 Hartley 归一化 DLT 4 点单应性 + 重投影误差体检 + 配置文件持久化；复用 VisualServoController)
  └── M1 skills (新增 PickPlaceSkill：继承 ISkill，优先级 50，13 态多物体整理状态机 + 持物安全抢占语义)
        └── tools/luma_pick_demo.cpp (轻量实机调试入口：inspect / calibrate / dry-run / execute + --step-pause)
```

---

## 三、核心算法与几何链路（Look-Then-Move + IBVS Pre-Grasp）

### 3.1 全局眼 4 点单应性（`luma::algo::HomographyMapper`）

1. **输入**：全局眼 IMX415 归一化像素点 $(u, v) \in [0, 1]^2$ 与桌面平面机械臂基座坐标 $(X, Y)$（单位 mm），至少 4 组不共线标定点。
2. **数值稳定性**：采用 **Hartley 各向同性归一化 DLT**（分别将图像点与桌面点平移至质心、缩放到平均距离 $\sqrt{2}$，构造 $8 \times 8$ 线性方程组经列主元高斯消去求解，再反归一化还原 $H$），纯 C++17 零外部库依赖，可在 WSL/CI 三矩阵（Release / ASan+UBSan / TSan）直接全量单测。
3. **可证伪自检**：拟合后自动计算全部标定点的 **RMS / Max 重投影误差（mm）**；退化共线、NaN/Inf、奇异矩阵或投影分母 $|w| < 10^{-6}$ 一律拒绝输出，绝不吐出飞点坐标。

### 3.2 腕眼 IBVS 精对准 + 确定性手眼偏置补偿

直接试图在 $Z = 90\text{mm}$ 贴脸位置做视觉伺服会因喷雾瓶填满视野或被夹爪/暖光灯盘遮挡而丢框。因此采用经典工业两段式精对准：

1. **悬停 IBVS 精对准（`kAligningWrist`）**：在视野清晰的高位 `hover_z_mm`（默认 `230mm`）以 `hover_pitch_deg`（可配）俯拍，使用 `VisualServoController` 将目标中心驱入目标像素点 `(align_target_u_norm, align_target_v_norm)` 的死区内并连续稳定 `align_stable_frames` 帧；
2. **手眼偏置与姿态切换（`kPreGraspOffset`）**：补偿腕部相机光心相对夹爪中心的已知固定偏置 `(grasp_offset_x_mm, grasp_offset_y_mm)`，张开夹爪至 `claw_open_deg`，切至 `grasp_pitch_deg` 并保持在安全高度 `pre_grasp_z_mm`；
3. **垂直下探 → 闭合 → 垂直抬升（`kDescending -> kClosingClaw -> kLifting`）**：纯 Z 轴慢速直线下探至 `grasp_z_mm`（强制 `>= max(SafetyLimits::z_min_mm, min_lamp_safe_z_mm)`），闭合夹爪至 `claw_close_deg`，再纯 Z 轴抬升至 `transit_z_mm` 越障平移。

---

## 四、多物体归位状态机（`PickPlaceSkill`，13 态）与持物安全不变量

```text
kIdle
  └─ startSession / 触发 ──▶ kScanningGlobal（机械臂停靠 scan_pose 不遮挡全局眼）
                               ├─ 过滤已在收纳区 / 越界目标；选最近有效目标 + 分配空闲收纳槽
                               ├─ 无剩余目标 ──▶ kReturningHome ──▶ kIdle
                               ▼
                         kApproachingCoarse（Homography 粗趋近 hover_z，张爪）
                               ▼
                         kAligningWrist（腕眼 IBVS 精对准；丢框/超步数有限重试后跳过防死循环）
                               ▼
                         kPreGraspOffset（手眼 XY 偏置补偿 + 切换抓取俯仰角）
                               ▼
                         kDescending（慢速垂直下探至 grasp_z）
                               ▼
                         kClosingClaw（闭合夹爪，置位 holding_object = true）
                               ▼
                         kLifting（垂直抬升至 transit_z）
                               ▼
                         kMovingToDrop（水平平移至固定收纳槽上方）
                               ▼
                         kPlacing（慢速垂直下放至 slot.place_z）
                               ▼
                         kReleasingClaw（张爪释放，置位 holding_object = false）
                               ▼
                         kRetracting（垂直抬离至 transit_z，槽位标记占用，计件 +1）
                               └─ 回到 kScanningGlobal 处理下一件（达上限或桌面清空则 kReturningHome）
```

### 持物安全抢占不变量（与 ADR-V2-001 对齐）

1. **`PreemptReason::kSafetyFault`**：无论是否持物，立刻发 `kStop` 原地锁死，**严禁发 `kHome`、严禁空中松爪**。
2. **`PreemptReason::kUserStop`**：
   - **空爪时**：优雅发 `kHome` 停泊并切回 `kIdle`；
   - **持物时**：严禁带着物体猛甩回零，也不得高空直接撒手，发 `kStop` 原地悬停 + 语音提示用户接住后再复位。
3. **`PreemptReason::kPreemptedByHigherSkill`**：仅作废内部状态与在途 `cmd_seq`，不发 `kHome`（软交接）。
4. **防无限重抓不变量**：`kScanningGlobal` 严格剔除落入任意收纳区半径内的物体，确保已归位物体不会被反复抓取。
5. **所有下发位姿二次安检**：`PickPlaceSkill` 在发出每一条 `kMovePose` 前均执行 `SafetyGuard::validatePose()` + `min_lamp_safe_z_mm` 双重预检，越界目标直接跳过或安全中止。
