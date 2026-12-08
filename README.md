# Luma Embodied Arm (`luma-arm`)

> **Why "Luma"?** 源自 *Lumen*（光通量）与 *Luminance*（辉度）——一盏拥有空间感知、离线语音交互、快慢双环决策与主动追光陪伴能力的桌面具身机械臂台灯。

基于 **RK3588 + 桌面 6 轴串口机械臂 + 端侧 NPU 视觉与离线语音** 的纯 C++17 具身智能桌面机械臂助手系统。

核心架构目标：**快慢双环解耦 + 混合零拷贝总线 + 三层物理安全兜底**，一套纯 C++17 代码支持单进程全栈闭环联调（`--mode=inproc`）与四进程故障域隔离守护部署（`luma-motiond` / `luma-visiond` / `luma-audiod` / `luma-braind`）。

---

## 文档导航（Documentation）

| 文档 | 内容说明 | 适合谁看 |
|---|---|---|
| **[docs/demo-guide.md](./docs/demo-guide.md)** | **完整 Demo 手把手实操指南**（安全红线、5 步渐进式通关、真机参数与排错速查） | **第一次上手 / 跑通 Demo 必看** |
| **[docs/adr/ADR-V3-001-pick-and-place.md](./docs/adr/ADR-V3-001-pick-and-place.md)** | **V3 桌面抓取与多物体整理（Pick & Place）架构设计**（单应性粗定位 + 腕眼 IBVS 精对准 + 13 态安全状态机） | 了解 V3 抓取架构与不变量 |
| **[docs/coding-standards.md](./docs/coding-standards.md)** | 实时 C++17 并发与可靠性编码规范（`CS-001`~`CS-010`） | 代码审查 / 架构贡献者 |
| **[docs/dev-issues.md](./docs/dev-issues.md)** | 真实硬件、驱动、声学、视觉与抓取排障台账（`ISS-001`~`ISS-016`） | 硬件移植 / 问题排查 |

---

## 架构概览

```text
  hal (串口/继电器/ALSA) ─▶ perception (RKNPU检测 + 离线KWS + MJPEG HUD) ─▶ core (事件总线/环形缓冲/DTO)
                                                                                 │
                 ┌───────────────────────────────────────────────────────────────┴────────────────────────────┐
                 ▼                                                                                            ▼
    skills + cognition (伴读 / 好奇心 / V3 13态抓取 + VLM护栏) ──▶ safety (三层物理安全围栏) ──▶ execution (NexArm控臂/离线TTS)
```

- **单进程全栈闭环 + 严格无环 DAG**：`core` → `safety / hal / algo / perception` → `execution / cognition` → `skills` → `app`，零循环依赖，核心层仅依赖 C++17 标准库与 POSIX 系统调用。
- **确定性物理安全底座**：底层 `SafetyGuard` 独立于视觉与大模型，强制守住底座限位（`ID1 ≤ +28°`）、桌面高度底线（`Z ≥ 60mm`）、防 NaN 与最低时长限速；所有工具默认 `--dry-run` / `inspect` 零运动，必须显式 `--execute` 才驱动物理硬件。
- **端侧多模态低延迟管线**：RK3588 NPU 自训 3 类模型（`~60 FPS`）+ `Drop-Oldest` 独立抓帧线程 + 到位锁死/低力矩伴读伺服 + 离线 `sherpa-onnx` 中文 TTS / KWS 与半双工防自激门控。
- **V3 桌面抓取与物品归位闭环（Pick & Place）**：零 OpenCV 依赖的 Hartley 归一化 4 点平面单应性（`HomographyMapper`）全局粗定位 + 腕眼闭环 IBVS 精对准 + 13 态 `PickPlaceSkill`（含灯盘净空底线、收纳区 55mm 防重抓、持物抢占防撒手及到位读回防丢包/防下垂保护）。
- **严苛质量门禁**：默认开启 `-Wall -Wextra -Wpedantic -Wshadow -Wconversion`，CI 覆盖 `Release`、`ASan+UBSan`、`TSan` 三矩阵（**22/22 测试全绿，0 数据竞争，含真实四进程 `kill -9` / `SIGSTOP` 看门狗验收**）。

---

## 快速开始（Quick Start）

### 1. PC / WSL 零硬件构建与测试

```bash
# Debug + ASan + UBSan（默认推荐）
cmake -S . -B build-asan -DCMAKE_BUILD_TYPE=Debug -DLUMA_ENABLE_ASAN=ON
cmake --build build-asan -j
ctest --test-dir build-asan --output-on-failure

# ThreadSanitizer 并发竞态检测
cmake -S . -B build-tsan -DCMAKE_BUILD_TYPE=Debug -DLUMA_ENABLE_TSAN=ON
cmake --build build-tsan -j
ctest --test-dir build-tsan --output-on-failure
```

### 2. RK3588 运行完整真机 Demo

> 完整硬件检查、零运动彩排（`--dry-run`）、浏览器 HUD 监控与语音交互剧本请务必先阅读 **[docs/demo-guide.md](./docs/demo-guide.md)**。

```bash
# 板端全特性编译（RKNPU + ALSA + 离线 Sherpa-ONNX TTS/KWS）
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DLUMA_ENABLE_RKNPU=ON -DLUMA_RKNN_INCLUDE_DIR=/root/luma-arm/assets \
  -DLUMA_ENABLE_ALSA=ON -DLUMA_ENABLE_SHERPA_ONNX=ON \
  -DLUMA_SHERPA_ONNX_DIR=/opt/luma/third_party/sherpa-onnx
cmake --build build -j$(nproc)

# 1) 先只读零运动体检机械臂串口
./build/luma_probe --serial /dev/ttyUSB0 1000000

# 2) 场景一（暗光伴读）零运动彩排（确认画面、状态机、TTS 与 KWS 均正常后，再将 --dry-run 换为 --execute）
taskset -c 4-7 ./build/luma_brain_demo \
  --model /root/luma-arm/assets/luma_yolov8n_3cls_rk3588.rknn \
  --camera /dev/video81 --serial /dev/ttyUSB0 --relay-serial /dev/ttyUSB1 \
  --tts-model-dir /opt/luma/models/vits-melo-tts-zh_en --tts-gain 1.0 \
  --kws-model-dir /opt/luma/models/kws-zh-en-chunk8 \
  --kws-keywords /opt/luma/models/kws-zh-en-chunk8/luma_keywords.txt \
  --conf 0.30 --mjpeg-port 8088 --assume-person --dry-run

# 3) 场景二（V3 桌面抓取与物品归位）：先零运动 inspect 核对单应性坐标，再执行 --mode execute --execute
./build/luma_pick_demo \
  --mode inspect \
  --global-cam /dev/video83 --wrist-cam /dev/null --no-arm \
  --model /root/luma-arm/assets/yolov8.rknn \
  --homography /root/luma-arm/config/desk_homography.cfg \
  --target bottle,cup --conf 0.20 --wrist-detector auto --frames 2

./build/luma_pick_demo \
  --mode execute --execute \
  --global-cam /dev/video83 --wrist-cam /dev/video81 --serial /dev/ttyUSB0 \
  --model /root/luma-arm/assets/yolov8.rknn \
  --homography /root/luma-arm/config/desk_homography.cfg \
  --target bottle,cup --conf 0.20 --wrist-detector auto --gripper-mask 0.68 \
  --hover-z 205 --hover-pitch -65 --align-dx 0.0 --align-dy -0.16 \
  --offset-x 14 --offset-y 0 \
  --pre-grasp-z 205 --grasp-z 140 --grasp-pitch -68 --transit-z 215 --min-z 75 \
  --claw-open -60 --claw-close 12 \
  --drop-x 335 --drop-y 10 --drop-z 145 \
  --max-objects 1 --mjpeg-port 8088 --duration-sec 85
```

> 抓取归位说明：`--drop-x / --drop-y / --drop-z` 为固定收纳槽目标坐标（周围默认带 `55 mm` 防重复抓取保护圈）；如需每步人工回车放行可追加 `--step-pause`，浏览器访问 `http://<RK3588_IP>:8088/` 可实时查看全局扫描与腕眼 IBVS 框。

---

## 内置命令行工具（`tools/`）

| 工具 | 作用 | 安全默认值 |
|---|---|---|
| `luma_probe` | 机械臂只读体检（固件版本、电压、6 轴姿态） | 仅只读，零运动 |
| `luma_move_demo` | 协议帧十六进制透明打印与安全微动验证 | 默认 `--dry-run` |
| `luma_vision_probe` | RKNPU 离线图片 / 实时相机检测与耗时探针 | 只读推理 |
| `luma_tts_probe` | 离线 `sherpa-onnx` TTS 播报与 ES8388 校准探针 | 仅音频输出 |
| `luma_kws_probe` | 离线 KWS 监听、声学回环与半双工防自激自证伪探针 | 仅音频收发 |
| `luma_servo_demo` | 独立双轴视觉伺服闭环与 MJPEG 调试工具 | 默认 `--dry-run` |
| `luma_brain_demo` | 场景一完整大脑总装入口（视觉 + 语音 + 状态机 + 控臂 + 灯控） | 默认 `--dry-run` |
| `luma_pick_demo` | V3 桌面抓取与归位调试入口（`inspect` / `calibrate` / `dry-run` / `execute` / `goto` + 双 UVC 分时复用 + 混合检测） | 默认 `--mode inspect`（零运动） |

---

## V2 四进程守护与 `systemd` 部署（`daemons/` & `deploy/systemd/`）

| 守护进程 | 职责与故障域边界 | 保活与看门狗动作 |
|---|---|---|
| `luma-motiond` | UDS Hub + NexArm + LCUS-1 + L3 安全门禁 + 分级看门狗 | `OOMScoreAdjust=-500`，断链毫秒级兜底 |
| `luma-visiond` | 双摄采集 + RKNPU + `ShmFramePool` 写者 | 崩溃停伺服但**保灯不断**，重启新建 SHM inode |
| `luma-audiod` | 离线 KWS + `AsyncTtsSpeaker`（跨进程 `flock` 保护 `i2c-7`） | 崩溃静默降级，不打断控臂与台灯 |
| `luma-braind` | `SkillRegistry` 多技能仲裁 + 2A 出口分流 + SHM 自愈重挂 | 崩溃立即停臂熄灯并锁存，重启显式解栓 |

安装与启停说明见 **[deploy/systemd/README.md](./deploy/systemd/README.md)**。

---

## 模块进度（滚动演进）

| 模块 | 职责 | 当前状态 |
|---|---|---|
| `core` | 冻结 POD DTO、覆盖型环形缓冲、防重入 `InProcEventBus`、`UdsMessageBus` 星型总线、`ShmFramePool` 无锁 Seqlock | ✅ Stage 2.2/2.3 全绿（ASan+TSan） |
| `safety` | 底座偏航围栏、桌面高度底线、防 NaN、限速保护 | ✅ 已完成并过 ASan+TSan（`SafetyGuard`） |
| `hal` | POSIX 串口、TCP/Mock 传输、LCUS-1 继电器、ALSA/ES8388 自愈与跨进程 `I2cBusLock` (`flock`) | ✅ 单测全绿 + RK3588 真机实测通过 |
| `algo` | 时间防抖滤波器、双轴视觉伺服控制器、零 OpenCV 依赖 4 点单应性（`HomographyMapper`） | ✅ 单测全绿 + 真机伺服居中与桌面单应性实测通过 |
| `perception` | C++17 RKNPU 检测、场景构建、MJPEG HUD、`AudioFrontEnd` + 离线 KWS（含半双工门控） | ✅ 单测全绿 + RK3588 真机声学/视觉实测通过 |
| `execution` | NexArm V1.0.2 状态机协议与驱动、`AsyncTtsSpeaker` + 离线 `SherpaTtsEngine` | ✅ 单测全绿 + RK3588 真机实测通过 |
| `cognition` / `skills` / `app` | `AgentHarness` 护栏、`SkillRegistry` 多技能仲裁、`PostReadingCuriositySkill`、`PickPlaceSkill`（13 态抓取）、`MotionWatchdog` 及四进程守护 | ✅ 全栈 **22/22** 单测全绿 + V1 伴读 / V3 桌面抓取真机实测通过 |

---

## License

[MIT](./LICENSE)
