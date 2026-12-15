# Luma 完整 Demo 手把手操作指南（Getting Started & Live Demo）

> **适合读者**：第一次上手 `luma-arm` 的开发者与复现者。
> 本文采用**「安全渐进式 5 步通关法」**：先零硬件跑通单测 → 再逐个单项体检（机械臂 / 视觉 / 喇叭 / 麦克风）→ 再零运动 `--dry-run` 全系统预演 → 最后才开启 `--execute` 真机物理闭环，确保每一步都**看得懂、可验证、不撞桌、不伤机**。

---

## 0. 你将跑通的完整闭环是什么？

在**场景一（暗光主动伴读）**完整 Demo 中，RK3588 端侧单个 C++17 进程（`luma_brain_demo`）将同时驱动 **视觉、语音、决策状态机、机械臂与实体暖光灯**：

```text
  [腕部相机 /dev/video81] ──▶ RKNPU 3类目标检测 (person / book / cell phone, ~60 FPS)
                                    │
  [板载麦克风 ES8388 Lch] ──▶ 离线 KWS 唤醒/打断 (你好露玛 / 你好 Luma / Hey Luma / 关闭台灯 / 恢复伴读)
         ▲                          ▼
         │ 半双工防自激门控    ReadingAssistSM 8 态伴读状态机 + AgentHarness 护栏
         │ (播报期自动静音)          │
         │                          ├──▶ SafetyGuard 三层物理围栏 ──▶ NexArm 机械臂 (/dev/ttyUSB0)
         │                          ├──▶ LCUS-1 USB 继电器 ─────────▶ 实体暖光灯盘 (/dev/ttyUSB1)
         └──────────────────────────┴──▶ 离线 TTS 异步播报 ─────────▶ 板载扬声器 (ES8388)
                                    └──▶ 旁路 MJPEG HUD (:8088) ────▶ 局域网浏览器实时看图
```

**典型交互剧场（端到端体验）**：
1. 桌面摊开一本书（或对着麦克风说 **`你好露玛`** / **`你好 Luma`** / **`Hey Luma`** 唤醒）。
2. 状态机 `kIdle → kOrienting → kObserving`，持续确认看书 **3 秒防抖**，经 `AgentHarness`（未配置云端 VLM 时自动降级本地规则引擎）确认后进入 `kApproaching`。
3. 机械臂在安全围栏内平滑移动到伴读位 → **继电器“咔哒”吸合点亮暖光灯** → **扬声器播报“我帮你把灯调亮一点”**（播报期间自动静音麦克风防自激，播完冷却 300ms 恢复监听）→ 进入 `kIlluminatingTrack`。
4. **缓慢左右/前后移动桌上的书**：机械臂以非阻塞视觉伺服实时把书保持在画面中央。
5. 对着麦克风说 **`关闭台灯`**（或把书合上/移走持续 5 秒）：机械臂立刻停追踪、关灯、播报提示语并平滑退回舒适停泊位（`kRetreating → kIdle`）。

---

## 1. 硬件拓扑与物理安全红线（动手前必看）

### 1.1 典型硬件清单与设备节点

| 外设 | 物理接口 | RK3588 Linux 设备节点 | 说明 |
|---|---|---|---|
| **主控板** | 12V DC 供电 | RK3588 (Debian 12 / Linux 6.1) | 4×A55 + 4×A76 + 6 TOPS NPU |
| **NexArm 6 轴机械臂** | USB-A (CH340) | `/dev/ttyUSB0` (`1000000 bps`) | 需加载 `ch341` 驱动，见 [Step 1](#step-1-机械臂与继电器零运动体检) |
| **LCUS-1 USB 继电器 + 5V 暖光灯** | USB-A (CH340) | `/dev/ttyUSB1` (`9600 bps`) | 控制末端暖光 LED 灯盘开关 |
| **腕部 UVC 摄像头** | USB-A | `/dev/video81` (`640×480 YUYV`) | 固定在夹爪旁，负责俯拍找书与视觉伺服 |
| **全局 MIPI 摄像头 (IMX415)** | MIPI CSI | `/dev/video62` (`1280×720 NV12`) | 可选，用于全局视角观测 |
| **板载声卡 (ES8388)** | 板载扬声器 + 咪头 | `hw:CARD=rockchipes8388,DEV=0` | 咪头仅接左声道 `L`；程序内置 I2C `0x17=0x18` 消噪校准 |

> [!WARNING]
> **四条物理安全红线（执行 `--execute` 前请逐条核对）**：
> 1. **净空检查**：清空机械臂半径 **45 cm** 内的水杯、笔记本电脑屏幕和脆弱物品；桌面留出空位摊开一本书。
> 2. **软件安全围栏基线**：底层 `SafetyGuard` 强制拦截所有越界指令——底座偏航 `ID1 ≤ +28°`（防撞墙，留 2° 缓冲）、高度 `Z ≥ 60 mm`（防砸桌）、伸展 `X ∈ [80, 400] mm`、单步时长 `≥ 200 ms`。
> 3. **随时急停手段**：终端按 **`Ctrl+C`** 可优雅退出；若出现任何机械异常，**直接拔掉机械臂 12V 电源**（最可靠的物理硬急停）。
> 4. **双 CH340 串口防混接**：机械臂和 LCUS-1 继电器均使用 CH340 芯片，重启或重插后 `/dev/ttyUSB0` 与 `/dev/ttyUSB1` 可能互换！**每次重插后务必先跑一次只读 `luma_probe` 确认谁是机械臂**，绝不盲跑 `--execute`。

---

## 2. 准备工作：编译与模型目录核对

### 2.1 在 PC / WSL 上构建（零硬件，CI 同款）

如果你只想先在电脑上熟悉代码和跑全套单元测试，不需要任何硬件：

```bash
# Debug + ASan + UBSan（内存越界与未定义行为检查）
cmake -S . -B build-asan -DCMAKE_BUILD_TYPE=Debug -DLUMA_ENABLE_ASAN=ON
cmake --build build-asan -j
ctest --test-dir build-asan --output-on-failure

# ThreadSanitizer（多线程数据竞争检查）
cmake -S . -B build-tsan -DCMAKE_BUILD_TYPE=Debug -DLUMA_ENABLE_TSAN=ON
cmake --build build-tsan -j
ctest --test-dir build-tsan --output-on-failure
```

**预期结果**：全部 **14/14 测试用例 PASSED**，0 编译警告、0 内存泄漏、0 数据竞争。

### 2.2 在 RK3588 开发板上构建（全特性开启）

通过 SSH 登录到 RK3588（`ssh root@<RK3588_IP>`）后，确认以下依赖与模型目录就位：

| 依赖 / 资产 | RK3588 推荐路径 | 用途 |
|---|---|---|
| `libasound2-dev` / `OpenCV` / `librknnrt` | 系统目录 (`/usr/lib`) | ALSA 音频、相机采集、RKNPU 推理 |
| `rknn_api.h` & 视觉模型 | `/root/luma-arm/assets/luma_yolov8n_3cls_rk3588.rknn` | 3 类专属检测模型（`person / book / cell phone`） |
| `sherpa-onnx` C API 共享库 | `/opt/luma/third_party/sherpa-onnx` | 离线 TTS / KWS 推理引擎 |
| 离线 TTS 语音模型 | `/opt/luma/models/vits-melo-tts-zh_en` | 中英混读离线人声合成 |
| 离线 KWS 唤醒模型 | `/opt/luma/models/kws-zh-en-chunk8` | 含 `encoder/decoder/joiner (.onnx)`、`tokens.txt`、`luma_keywords.txt`（模板见 [config/luma_keywords.txt](../config/luma_keywords.txt)） |

若修改了代码需要重新编译，在板端 `/root/luma-arm` 目录执行：

```bash
cd /root/luma-arm

cmake -S . -B build \
  -DCMAKE_BUILD_TYPE=Release \
  -DLUMA_ENABLE_RKNPU=ON \
  -DLUMA_RKNN_INCLUDE_DIR=/root/luma-arm/assets \
  -DLUMA_ENABLE_ALSA=ON \
  -DLUMA_ENABLE_SHERPA_ONNX=ON \
  -DLUMA_SHERPA_ONNX_DIR=/opt/luma/third_party/sherpa-onnx

cmake --build build -j$(nproc)
ctest --test-dir build --output-on-failure
```

**预期结果**：编译 0 警告，`ctest` **14/14 PASSED**，并在 `build/` 下生成全部 7 个工具：`luma_probe`、`luma_move_demo`、`luma_vision_probe`、`luma_tts_probe`、`luma_kws_probe`、`luma_servo_demo`、`luma_brain_demo`。

---

## 3. 五步渐进式实操通关（在 RK3588 上执行）

以下每一步均默认你已 `ssh` 登录 RK3588 并位于 `/root/luma-arm` 目录。

### Step 1：机械臂与继电器零运动体检

**目的**：不让机械臂动一毫米，先确认串口绑定正确、供电电压正常、姿态读数健康。

```bash
# 1. 列出当前接入的 USB 串口和摄像头节点
ls -l /dev/ttyUSB* /dev/video81 /dev/video62 2>/dev/null

# 2. 对 /dev/ttyUSB0 执行只读零运动握手（若超时，改试 /dev/ttyUSB1）
./build/luma_probe --serial /dev/ttyUSB0 1000000
```

**成功标准**：看到类似如下输出即通过：
```text
[OK] Firmware: ESP32=1.0.2, AT32=1.0.2
[OK] Supply Voltage: 12345 mV (12.345 V)
[OK] Pose: X=93 Y=0 Z=149 Pitch=-28.4 Roll=0 Claw=-30 (BaseYaw=-0 deg)
[OK] Servos(1..6): ID1=2046 ID2=2607 ID3=1135 ID4=2018 ID5=2047 ID6=1712
```

> **提示**：若 `/dev/ttyUSB0` 读出 `ESP32=1.0.2`，则 **`/dev/ttyUSB0` = 机械臂**、**`/dev/ttyUSB1` = 暖光灯继电器**；若反了，后续命令对调 `--serial` 和 `--relay-serial` 即可。

---

### Step 2：视觉（NPU）与语音（TTS + KWS）单项验机

在把所有模块拼在一起之前，花 1 分钟分别验证“眼睛、嘴巴、耳朵”都正常工作：

#### 2A. 测眼睛（RKNPU + 腕部相机）
在机械臂下方放一本摊开的书，执行：

```bash
./build/luma_vision_probe \
  --model /root/luma-arm/assets/luma_yolov8n_3cls_rk3588.rknn \
  --camera /dev/video81 --width 640 --height 480 --frames 5 --conf 0.30
```

**成功标准**：每帧 `npu` 耗时约 **16~20 ms**，输出中出现 `has_book=1` 及 `book conf=...`。

#### 2B. 测嘴巴（离线中文 TTS 播报 + ES8388 自动消噪）
> 建议使用 `taskset -c 4-7` 绑到 RK3588 的 4 个 Cortex-A76 大核，保证合成实时率 `RTF < 1.0`。

```bash
taskset -c 4-7 ./build/luma_tts_probe \
  --model-dir /opt/luma/models/vits-melo-tts-zh_en \
  --gain 1.0 \
  --text "你好，我是 Luma，语音系统自检通过。"
```

**成功标准**：板载喇叭清晰、无刺耳爆音地念出中文和英文 “Luma”，终端打印 `i2c_fix_count=1` 且 `audio_errors=0`。

#### 2C. 测耳朵（离线 KWS 真人唤醒监听）
运行 15 秒实时监听模式，对着 RK3588 板载左侧咪头清晰说出 **`你好露玛`**（或 **`你好 Luma`** / **`Hey Luma`**）、**`关闭台灯`**、**`恢复伴读`**：

```bash
taskset -c 4-7 ./build/luma_kws_probe \
  --mode listen \
  --kws-model-dir /opt/luma/models/kws-zh-en-chunk8 \
  --kws-keywords /opt/luma/models/kws-zh-en-chunk8/luma_keywords.txt \
  --duration-sec 15
```

**成功标准**：说出指令后约 0.5~1.5 秒内终端打印 `[KWS] keyword=你好露玛 cmd=kWake`（或 `你好Luma` / `Hey_Luma`）、`cmd=kStop`、`cmd=kResume`，且结束后 `xrun_recoveries=0`。

> **进阶自检（可选）**：也可以跑一键声学半双工自证伪实验（喇叭播报时检验防自激门控是否拦截误触发）：
> ```bash
> taskset -c 4-7 ./build/luma_kws_probe \
>   --mode self-test \
>   --kws-model-dir /opt/luma/models/kws-zh-en-chunk8 \
>   --kws-keywords /opt/luma/models/kws-zh-en-chunk8/luma_keywords.txt \
>   --tts-model-dir /opt/luma/models/vits-melo-tts-zh_en \
>   --tts-gain 1.2
> ```

---

### Step 3：全系统 `--dry-run` 零运动彩排（强烈建议先跑这一步）

**目的**：加载 **视觉 NPU + 状态机 + MJPEG 实时画面 + TTS 语音 + KWS 唤醒打断** 全部真实模块，但**绝不向机械臂和继电器下发任何动作字节**（`--dry-run`），让你在电脑浏览器里亲眼看懂状态机怎么跳、语音怎么交互。

```bash
taskset -c 4-7 ./build/luma_brain_demo \
  --model /root/luma-arm/assets/luma_yolov8n_3cls_rk3588.rknn \
  --camera /dev/video81 \
  --serial /dev/ttyUSB0 \
  --relay-serial /dev/ttyUSB1 \
  --tts-model-dir /opt/luma/models/vits-melo-tts-zh_en \
  --tts-gain 1.0 \
  --kws-model-dir /opt/luma/models/kws-zh-en-chunk8 \
  --kws-keywords /opt/luma/models/kws-zh-en-chunk8/luma_keywords.txt \
  --conf 0.30 \
  --mjpeg-port 8088 \
  --assume-person \
  --dry-run
```

**现在请体验以下 3 个动作**：
1. **打开实时 HUD 监控**：在你的电脑浏览器地址栏输入 **`http://<RK3588_IP>:8088/`**，你会看到腕部相机实时画面、绿色 `book` 检测框，以及顶部状态条：`DRY state=kIdle lux=-1.0 pwm=0% vlm=0/0 servo=0 drop=0`。
2. **模拟看书**：把一本摊开的书放到镜头下方保持 3 秒 → 观察顶部状态依次推进 `kIdle → kOrienting → kObserving → kConfirmingVlm → kApproaching → kIlluminatingTrack`，`pwm` 变为 `75%`，同时喇叭播报 **`"我帮你把灯调亮一点"`**，终端持续打印 `[SERVO] ... [DRY]`。
3. **语音打断**：对着板载咪头说 **`关闭台灯`** → 观察终端打印 `[KWS] keyword=关闭台灯 cmd=kStop`，`pwm` 立刻归 `0%`，喇叭播报 **`"好的，我先退回"`**，状态退回 `kIdle`。

按 **`Ctrl+C`** 优雅退出，核对末尾 `[SUMMARY]` 统计行（关注 `dropped=0`、`kws_xruns=0`）。

---

### Step 4：启动 `--execute` 真机全闭环伴读 Demo

> [!CAUTION]
> **最终起飞前检查（10 秒）**：
> - [ ] 桌面半径 45 cm 无障碍物，书本放在机械臂前方偏右桌面（约 `X=220~260mm, Y=-20~-95mm`）。
> - [ ] 已通过 Step 1 确认 `/dev/ttyUSB0` 是机械臂、`/dev/ttyUSB1` 是继电器。
> - [ ] 已通过 Step 3 确认浏览器 `http://<RK3588_IP>:8088/` 可正常看到画面且无异常。
> - [ ] 一只手可以随时按键盘 **`Ctrl+C`** 或拔掉机械臂 12V 电源。

执行完整真机闭环命令（按 `Ctrl+C` 随时退出）：

```bash
taskset -c 4-7 ./build/luma_brain_demo \
  --model /root/luma-arm/assets/luma_yolov8n_3cls_rk3588.rknn \
  --camera /dev/video81 \
  --serial /dev/ttyUSB0 \
  --relay-serial /dev/ttyUSB1 \
  --tts-model-dir /opt/luma/models/vits-melo-tts-zh_en \
  --tts-gain 1.0 \
  --kws-model-dir /opt/luma/models/kws-zh-en-chunk8 \
  --kws-keywords /opt/luma/models/kws-zh-en-chunk8/luma_keywords.txt \
  --conf 0.30 \
  --mjpeg-port 8088 \
  --assume-person \
  --auto-search \
  --execute
```

> **核心参数速懂**：
> - `--assume-person`：单腕部相机俯拍桌面通常只看得到书和手、看不到全身，加此参数用于单摄伴读闭环测试。
> - `--auto-search`：如果开机初始姿态看不到书，在 `kIdle` 态每隔 1.5 秒按安全预检点位自动扫描桌面寻书。
> - `--execute`：真正向机械臂与继电器下发物理动作指令（不加则默认 `--dry-run`）。

#### 进阶：一脑双摄协同（全局眼 IMX415 + 腕部眼 UVC）与客观验灯闭环

当腕部相机初始停泊在**完全看不到书**的位置时，可同时开启全局眼 `/dev/video62`（NPU Core 1，负责宏观找人/找书粗定位 + 客观验证实体灯亮灭）与腕部眼 `/dev/video81`（NPU Core 0，负责近景精定位与 12.5 Hz 视觉伺服）；浏览器 `:8088` 将自动左右拼接显示 **`[全局眼 | 腕部眼]`** 双路画面。

若暂未接入外部免驱 USB 麦克风，可用 `--simulate-wake-ms 1200` 模拟收到唤醒事件完成全链路验证：

```bash
taskset -c 4-7 ./build/luma_brain_demo \
  --model /root/luma-arm/assets/luma_yolov8n_3cls_rk3588.rknn \
  --camera /dev/video81 \
  --global-camera /dev/video62 \
  --global-rotate 270 \
  --global-roi-ymin 0.30 \
  --serial /dev/ttyUSB0 \
  --relay-serial /dev/ttyUSB1 \
  --tts-model-dir /opt/luma/models/vits-melo-tts-zh_en \
  --tts-gain 1.0 \
  --conf 0.30 \
  --mjpeg-port 8088 \
  --assume-person \
  --simulate-wake-ms 1200 \
  --simulate-stop-after-lit-sec 6 \
  --save-snap /tmp/e2e_run \
  --duration-sec 30 \
  --execute
```

**验收标志**：终端依次出现 `[SIM-WAKE]` → `[DETECT] Wrist eye acquired book!` → `[RELAY] -> ON` → `[LIGHT-VERIFY-ON] ... confirmed=YES` → 连续 `[SERVO]` 居中 → `[RELAY] -> OFF` → `[LIGHT-VERIFY-OFF] ... confirmed_off=YES`，并在 `/tmp/` 生成开灯前/开灯中/关灯后 5 张对照抓拍。

**完整通关体验剧本（建议按顺序试一遍）**：
1. **自动寻书 & 开灯伴读**：把摊开的书放在桌面上 → 机械臂自动扫视找到书（`[DETECT] Book acquired!`）→ 观察 3 秒确认 → 调整到伴读高度 → **暖光灯盘点亮（`[RELAY] -> ON`）** → **播报“我帮你把灯调亮一点”**。
2. **动态追书（视觉伺服）**：在 `kIlluminatingTrack` 状态下，把书向左右或前后轻轻挪动 5~10 cm → 机械臂平滑跟踪把书重新居中，浏览器 HUD 中 `servo=` 计数递增。
3. **语音急停关灯**：对着板载左侧咪头清晰说 **`关闭台灯`** → 立刻停追踪、继电器断开熄灯（`[RELAY] -> OFF`）、播报“好的，我先退回”、机械臂优雅回到舒适停泊位。
4. **合书自动晚安**：再次放书触发亮灯后，系统进入**书本优先伴读模式**（只要书仍摊开就不因近景看不到人而误关灯，同时伴读期 `book` 维持置信度自动滞回降至 `--track-conf 0.18` 以抵御暖光反光与翻页遮挡）；把书合上或拿走并持续 **18 秒**（可用 `--book-lost-ms` 调节）或语音说 `关闭台灯` → 自动熄灯、播报“看书结束，晚安”并归位。

#### V2 路线 B 演出：合书后主动寻人（4A 刷手机歪头凝视提醒 + 4C 离席休眠）

在双摄命令基础上追加 `--enable-curiosity --curiosity-demo-fast` 即可开启 V2 `PostReadingCuriositySkill` 现场演出（无需连云端 VLM，断网自动走离线规则降级）：

```bash
taskset -c 4-7 ./build/luma_brain_demo \
  --model /root/luma-arm/assets/luma_yolov8n_3cls_rk3588.rknn \
  --camera /dev/video81 --global-camera /dev/video62 --global-rotate 270 \
  --serial /dev/ttyUSB0 --relay-serial /dev/ttyUSB1 \
  --tts-model-dir /opt/luma/models/vits-melo-tts-zh_en --tts-gain 1.0 \
  --kws-model-dir /opt/luma/models/kws-zh-en-chunk8 \
  --kws-keywords /opt/luma/models/kws-zh-en-chunk8/luma_keywords.txt \
  --conf 0.30 --mjpeg-port 8088 \
  --enable-curiosity --curiosity-demo-fast --execute
```

- **演法**：① 桌前放一本摊开的书点亮伴读灯；② 合上或拿走书满 `5s` → 关灯交棒，机械臂自动抬头（`pitch=-15°`）左右三角度巡检寻人；③ 若你在全局眼镜头前拿起手机刷满 `6s` → 机械臂无声歪头（`roll=+18°`）凝视 `3s`（若期间放下手机则克制安静收拢；仍在刷才开口俏皮提醒并回位 `4A`）；若你直接离开座位则零语音安静回位（`4C`）。

#### 进阶：聆构 R1 六麦 DOA 声源定位全栈转向（`config/doa_calibration.cfg` + 单/四进程）

接入聆构 R1 六麦阵列（`/dev/luma_doa`）后，系统支持在**“声音出现 + 唤醒词 `你好露玛`”**触发时自动将机械臂底座转向声源方向，并严格遵守靠墙硬限位（`[-115°, +28°]`，靠墙临近钳位 `≤ +28°/2366` + `35°` 后向盲区拒止）与低力矩护栏（`R ≤ 250mm`）：

```bash
# 1) 多方位零偏与极性标定（自动持久化至 config/doa_calibration.cfg）
./build/luma_doa_demo --mode calibrate --doa-serial /dev/luma_doa \
  --doa-config config/doa_calibration.cfg

# 2) 单进程全栈：先 --dry-run 预演，确认 DOA 映射与状态机切入 kOrienting 后再换为 --execute
taskset -c 4-7 ./build/luma_brain_demo \
  --model /root/luma-arm/assets/luma_yolov8n_3cls_rk3588.rknn \
  --camera /dev/video81 --serial /dev/luma_nexarm --relay-serial /dev/luma_relay \
  --audio-device plughw:CARD=Device,DEV=0 --no-i2c-fix \
  --tts-model-dir /opt/luma/models/vits-melo-tts-zh_en --tts-gain 1.0 \
  --doa-serial /dev/luma_doa --doa-config config/doa_calibration.cfg \
  --mjpeg-port 8088 --execute

# 3) 四进程故障域隔离全栈（luma-audiod -> luma-braind -> luma-motiond --execute）
./build/luma-motiond --socket /tmp/luma_bus.sock --serial /dev/luma_nexarm --baud 1000000 --execute &
./build/luma-braind  --socket /tmp/luma_bus.sock &
./build/luma-audiod  --socket /tmp/luma_bus.sock --doa-serial /dev/luma_doa \
  --doa-config config/doa_calibration.cfg
```

- **验收标志**：喊出 **`你好露玛`** 后，单进程终端输出 `[DOA] raw=... -> tgt=... status=kMove` → `[CMD] kLookAtYaw OK ... [EXEC]` → `[STATE] kIdle -> kOrienting`（`look_at_ok >= 1, look_at_fail = 0`）；四进程侧 `luma-audiod` 计数 `doa_rx >= 1, voice_sent >= 1`、`luma-braind` 下发 `motion_cmds >= 1`、`luma-motiond` 打印 `[MOTIOND] kLookAtYaw OK ... [EXEC]` 且 `readback_ok >= 1, readback_fail = 0`。

---

## 4. 关键状态与日志对照表

运行过程中，终端和浏览器 HUD 顶部会同步显示状态机的 8 个核心状态：

| 状态名 | 含义 | 触发离开条件 |
|---|---|---|
| `kIdle` | 待机监听（灯灭） | 看到人+书且暗光，或语音说 `你好露玛` / `你好 Luma` / `Hey Luma` |
| `kOrienting` | 转向寻人/寻书 | 检测到目标进入 `kObserving`；12s 超时归位 |
| `kObserving` | 3 秒防抖观察期 | 持续看书 3s 进入 `kConfirmingVlm`；丢失 5s 回 `kIdle` |
| `kConfirmingVlm` | 认知确认（VLM / 本地规则降级） | 确认看书进入 `kApproaching`；玩手机则拒绝开灯回 `kIdle` |
| `kApproaching` | 安全预检并移向伴读位 | 移动完成 → 亮灯 + TTS 播报 + 启动追书 → `kIlluminatingTrack` |
| `kIlluminatingTrack` | 伴读照明 + 实时视觉伺服追书（书本优先 + 0.18 滞回抗眩光） | 说 `关闭台灯`、合书持续 18s（可配）或环境变亮 → `kRetreating` |
| `kRetreating` | 停追踪 + 关灯 + 播报告别 + 归位 | 回位完成 → `kIdle` |
| `kSafeFault` | 安全熔断静止保持 | 10s 自动冷却或语音说 `恢复伴读` → 归位回 `kIdle` |

---

## 5. 常见踩坑速查表（Troubleshooting）

遇到问题先看下表；更深入的底层硬件/驱动根因与修复记录请参阅 [docs/dev-issues.md](./dev-issues.md)。

| 现象 | 常见原因 | 解决办法 |
|---|---|---|
| SSH 突然连不上或 `scp` 卡死 | RK3588 USB Wi-Fi 空闲休眠（`ISS-007`） | 通过 1.5Mbps 有线调试串口执行 `ping -c 2 <网关IP>` 唤醒网卡（**注意**：严禁向串口粘贴含 `fiq` 字样文本，若误进 `debug>` 输入 `console` 回车恢复） |
| `luma_probe` 读串口超时或乱码 | ① `/dev/ttyUSB0` 与 `ttyUSB1` 互换；② CH340 刚打开引发 ESP32 复位（`ISS-002`） | 重试一次 `luma_probe`，或改测 `/dev/ttyUSB1`；若板子重启后无 `/dev/ttyUSB*`，确认已加载 `ch341` 内核模块 |
| 继电器咔哒响但暖光灯不亮 | 负载侧接线松动或供电口未插紧（`ISS-008`） | 断电检查继电器 `COM/NO` 端子与 5V 灯盘供电线 |
| 说话唤醒不灵敏，或 `rms=-96.0dBFS` | ① 重启后板载左咪头增益未开；② 板载咪头仅接左声道，或距离较远/语速过快（`ISS-009`/`ISS-010`） | 先跑 Step 2C 看 `rms`：若为 **`-96.0dBFS`**（纯静音），先执行 `amixer -c 1 sset 'Left Channel' 6` 开左声道增益（正常环境底噪约 `-50~-60 dBFS`）；距离咪头 0.3~1.0 米清晰说出 `你好露玛` / `你好 Luma` / `Hey Luma` / `关闭台灯` / `恢复伴读` |
| 喇叭声音太小或无声 | 默认 `--tts-gain 0.65` 偏保守，或 ALSA 混音器被复位 | 启动命令显式传 `--tts-gain 1.0`（最大建议 `1.2`）；若仍无声，检查 `amixer -c 1 sget 'Speaker'` 与 `'spk switch'` |
| 浏览器打不开 `:8088` | PC 与 RK3588 不在同一局域网，或忘记加 `--mjpeg-port 8088` | 确认 `ping <RK3588_IP>` 可通；检查终端是否有 `[FAIL] Cannot bind MJPEG port`（可能上个进程未退出，执行 `pkill luma_brain_demo`） |
| 腕部相机一直搜不到书 | 桌面光照极暗、书页未摊开或初始离书太远 | 先打开 `:8088` 实时画面看书本是否在视野内、绿色 `book` 框是否出现；必要时把 `--conf` 从 `0.30` 略降至 `0.25` |

---

## 6. 延伸阅读

- **编码与实时并发规范**：[docs/coding-standards.md](./coding-standards.md)（`CS-001`~`CS-010`）
- **工程排障与实测台账**：[docs/dev-issues.md](./docs/dev-issues.md)（`ISS-001`~`ISS-010`）
- **自定义模型微调与 RKNN 导出脚本**：[scripts/luma_autolabel_and_train.py](../scripts/luma_autolabel_and_train.py)、[scripts/luma_export_rknn.py](../scripts/luma_export_rknn.py)
