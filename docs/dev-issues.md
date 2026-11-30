# Luma 开发工程问题台账（`dev-issues.md`）

> **维护规范**：开发调试、构建、算法与真机联调中遇到的真实阻塞问题、硬件/模型限制与工程坑点，统一按 `ISS-NNN` 编号简明追加至本台账，便于后续复盘与系统性调整。
> 状态标识：`🔴 未解决` ｜ `🟡 已规避` ｜ `🟢 已根治`
> 解决并提炼出通用准则/面试讲法后，同步沉淀至 [coding-standards.md](coding-standards.md)（`CS-NNN`）或求职工作区痛点库（`PP-NNN`）。

---

## 问题总览索引

| 编号 | 日期 | 模块 | 状态 | 一句话问题 | 关联沉淀 |
|---|---|---|---|---|---|
| `ISS-001` | 2026-11-27 | `perception/app` | 🟢 已根治 | 单线程抓帧 + `sleep(450ms)` 消费 V4L2 4 帧旧缓冲引发伺服过冲 | `CS-007` / `PP-005` |
| `ISS-002` | 2026-11-27 | `hal/execution` | 🟡 已规避 | CH340 打开串口 DTR/RTS 跳变引发 ESP32 复位及偶发 `0x0B` 死锁 | `CS-007` |
| `ISS-003` | 2026-11-28 | `cognition/build` | 🟢 已根治 | WSL 与 GitHub CI 无 `libcurl-dev` / `nlohmann/json` 阻断云端 VLM 编译 | `cloud_vlm_provider.cpp` |
| `ISS-004` | 2026-11-29 | `perception` | 🟢 已根治 | 三代 COCO 预训练模型（`yolov5s`/`yolov8`/`yolo11`）近距俯拍摊开白页书本均漏检 | v2 3 类 `.rknn` 原痛点图 `book 0.92`（62 FPS）、空桌 0 误检，已跑通 `--execute` 真机闭环 |
| `ISS-005` | 2026-11-29 | `perception` | 🟢 已根治 | 腕部相机底部约 20% 黑色夹爪自遮挡被误检为 `cell phone`/`chair` | 已通过专属 3 类 `.rknn` 负样本训练消除误检（`has_phone=0` / `0.002`） |
| `ISS-006` | 2026-11-30 | `perception/hal` | 🟢 已根治 | 全局 MIPI 相机 `/dev/video62`（IMX415）冷启动首帧全黑噪点 | `CS-008` / `PP-006`（GStreamer 3A 预热丢 25 帧 / `802ms` 首帧清晰出图） |
| `ISS-007` | 2026-11-30 | `ops/hal` | 🟡 已规避 | RK3588 USB Wi-Fi 空闲休眠导致 SSH/SCP 偶发假死超时 | `CS-008` / `PP-006`（`COM8` 有线串口唤醒 + SSH/板端命令双超时红线） |
| `ISS-008` | 2026-11-30 | `hal/algo` | 🟢 已根治 | `PosixSerialTransport` 缺 `9600` 标准波特率 + 俯拍伺服 `x_sign` 反向 + 负载断触排查 | `CS-008` / `PP-006`（全默认参数跑通真灯 22 步居中，IMX415 同位姿实证亮/灭） |

---

## 详细记录

### `ISS-001`｜V4L2 历史帧积压与同步阻塞导致视觉伺服过冲（🟢 已根治）
- **现象**：早先 `luma_servo_demo` 出现机械臂连续向同一方向“甩过头”、画面卡顿约 0.5 秒。
- **根因**：V4L2 驱动默认环形队列缓存 4 帧旧图，叠加发送串口指令后 `sleep(450ms)`，导致控制环消费半秒前的过期偏差。
- **当前处理与后续调整**：已在 `M0 app` 落地独立抓帧线程 + `CAP_PROP_BUFFERSIZE=1` + `LatestFrameSlot`（`Drop-Oldest`）+ 10~15Hz 非阻塞伺服（[latest_frame_slot.hpp](../include/luma/app/latest_frame_slot.hpp)、[luma_brain_demo.cpp](../tools/luma_brain_demo.cpp)）。

### `ISS-002`｜CH340 串口 DTR/RTS 电平跳变导致 ESP32 冷复位与首包超时（🟡 已规避）
- **现象**：打开 `/dev/ttyUSB0` 后立刻发 `0x0B` 查询坐标会超时或卡死返回垃圾数据。
- **根因**：CH340 打开时默认拉动 DTR/RTS 触发 NexArm 板载 ESP32 进入约 1~2 秒冷复位窗口。
- **当前处理与后续调整**：连接后对首帧只读查询做基于 `steady_clock` 的退避重试（4 次 × 250ms）；异常死锁时通过串口 RTS 复位恢复。

### `ISS-003`｜WSL 与 GitHub CI 缺乏 `libcurl-dev` / `nlohmann/json` 依赖（🟢 已根治）
- **现象**：环境探测显示 WSL 与 CI `ubuntu-24.04` 均未安装 `libcurl-dev` 和 `nlohmann/json`，直接引入会导致编译阻断。
- **根因**：希望保持 CI 零额外 `apt` 依赖且全库跨平台可测。
- **当前处理与后续调整**：实现零三方依赖的 `IHttpClient` + POSIX `curl --config -`（API Key 与载荷经 `stdin` 和 `0600` 临时文件传递，绝不进 `argv`）+ 轻量级结构化 JSON 解析器（[cloud_vlm_provider.cpp](../src/cognition/cloud_vlm_provider.cpp)），并在无 Key/断网时自动降级 `RuleFallbackProvider`。

### `ISS-004`｜三代 COCO 预训练模型近距俯拍摊开白页书本均漏检（🟢 已根治）
- **现象**：2026-11-29 RK3588 同场实测中，机械臂巡检至 `X=250, Y=-95, Z=320, Pitch=-45°` 已将整本摊开的书清晰拍入腕部相机 `/dev/video81` 左上方约 45% 画面。三代官方 COCO-80 预训练模型在 `bus.jpg` 均正常 5/5 检出（`yolov5s` 19.49ms / `yolov8` 17.17ms / `yolo11` 21.13ms），但在该实时摊开白页书本画面（`conf=0.15`）下全部返回 **`0` 个 `book`**（其中 `yolo11` 将书本 `[0,4,330,406]` 误检为 `laptop 0.27`）。
- **根因**：COCO-80 数据集中“书”多为合上彩色封面或书架侧拍；浅色桌面上近距俯拍纯白摊开书页对比度低、边界特征与平板/笔记本电脑高度接近，属于通用 COCO 预训练权重的域盲区（Domain Gap）。
- **v1 → v2 本地炼丹与 RK3588 NPU 验证**：
  - `v1`：本机 WSL + RTX 4070（全链路部署于 `E:\luma-ml`，C 盘零占用），采图 98 张，改用 `GroundingDINO-Base` 自动标注、关闭早停（`patience=0`）60 轮微调 3 类 `YOLOv8n` 并经 `rknn-toolkit2==2.3.2`（`onnx==1.17.0`）编译导出 INT8 `.rknn`（`4.08 MB`）。板端实测原痛点图 `fullbook_b_latest.jpg` 从 `0` 跃升至 `book 0.89`（`17.55 ms / 56.97 FPS`），但实时暗光检验暴露了因 `empty=0/98`、`imgs_with_person=97/98` 导致的暗阴影误检 `person 0.64`。
  - `v2`（[luma_autolabel_and_train.py](../scripts/luma_autolabel_and_train.py)、[luma_export_rknn.py](../scripts/luma_export_rknn.py)）：补采 66 帧无手独立放书+空桌负样本（拆分 62 正样本 + 24 张多亮度空桌强制 `EMPTY NEG` + 50% 合成暗光增强，`conf=0.35`，共 262 图：`book 231 / person 246 / cell_phone 23 / empty_neg 33 / dark_aug 78`；加严 `person` 框过滤面积≤45%、均值亮度≥40 且启用 `hsv_v=0.70`）。60 轮训练验证集 **`Val mAP50=0.9198`、`mAP50-95=0.8190`、`book AP50=0.9980`**。
  - **RK3588 NPU 三项基准实测**：① 原 0 检出痛点图 `fullbook_b_latest.jpg`：**`16.09 ms (62.14 FPS)`**，精准检出 **`book conf=0.92 [2,21,375,401]`**，且消除了 v1 残留的左侧 `person` 误检（`has_person=0 has_phone=0`）；② 暗光斜切叠书旧失败帧 `test_dimbook.jpg`（`16.39 ms`）：`person` 暗部幻觉清零（`0` 误检，极端无字侧脊仍待更多角度覆盖）；③ 纯空桌面 `frame_0066.jpg`（`16.48 ms`）：**`0` 检出**；④ `/dev/video81` 6 秒实时 `--dry-run`（桌面已清空）：桌面/键盘/鼠标/夹爪全程 **`0 book / 0 cell phone`**（仅最左侧露出的暖色木地板边触发 `person 0.50~0.68`，不影响 `--assume-person` 腕部伴读流程，后续接全局眼 IMX415 找人）。
- **真机 `--execute` 物理闭环验收**：2026-11-29 实机摆书后执行 `/root/luma-arm/build/luma_brain_demo --model /root/luma-arm/assets/luma_yolov8n_3cls_rk3588.rknn --camera /dev/video81 --execute --assume-person --auto-search --conf 0.30 --duration-sec 16`（抓拍 `rk3588_v2_exec_init.jpg` → `rk3588_v2_exec_latest.jpg`），HUD 实证从 `EXEC state=kIdle pwm=0% vlm=0/0 servo=0` 完整推进至 **`EXEC state=kIlluminatingTrack lux=-1.0 pwm=75% vlm=1/1 servo=9 drop=0`**，机械臂安全围栏内物理执行搜书、3 秒观察确认、`RuleFallbackProvider` 决策调光 75% 与 9 步连续视觉伺服跟踪，正式终结端侧白页书本漏检盲区。

### `ISS-005`｜腕部相机底部黑色夹爪自遮挡被误检为 `cell phone` / `chair`（🟢 已根治）
- **现象**：同一实机抓拍画面底部约 20% 存在机械臂黑色平行夹爪，在 `conf=0.15~0.22` 时被 `yolov5s` 误检为 `cell phone (0.17~0.20)`，被 `yolov8` 误检为 `chair (0.22)`。
- **根因**：黑色长方形夹爪轮廓在低置信度下与深色手机/椅背相似；若不屏蔽，会导致 `RuleFallbackProvider` 误判“用户在玩手机”而拒绝开灯。
- **当前处理与验证结果**：已在 [luma_brain_demo.cpp](../tools/luma_brain_demo.cpp) 保留 `--gripper-mask-ratio 0.78` 作为运行时兜底，并通过上述 3 类专属微调（搭配 `GroundingDINO` 底部夹爪过滤 + 键盘/鼠标干扰抑制）导出 `luma_yolov8n_3cls_rk3588.rknn`；在 RK3588 NPU `fullbook_b_latest.jpg`（`cell phone` 最大得分 `0.0020`）、`frame_0010/0055/0095` 及实时 `/dev/video81` 下均实现 **`has_phone=0`**，夹爪不再触发手机误检。

### `ISS-006`｜全局 MIPI 相机 `/dev/video62`（IMX415）冷启动抓拍全黑噪点（🟢 已根治）
- **现象**：2026-11-29 实机探测 `/dev/video62` 通过 GStreamer NV12 能正常出帧，但冷启动首帧呈全黑高噪点，无法发挥全局找人/坐姿作用。
- **根因**：Debian 12 下 `rkisp1` 依赖后台 `rkaiq_3A_server` 对 Sony IMX415 做自动曝光/自动增益（AE/AGC）闭环收敛；相机流刚打开的前 ~15~25 帧（约 `0.8~1.5s`）处于曝光未收敛窗口，直接抓取首帧即得到极暗噪点图。
- **处理与实测验证**：确认 `rkaiq_3A_server` 运行正常且先前稳态抓拍 `/tmp/imx415_ae_snap_latest.jpg`（`185 KB`）画面清晰；在 [luma_brain_demo.cpp](../tools/luma_brain_demo.cpp) 新增 `warmupCameraFrames()` 与 `--warmup-frames` 参数（默认 `-1` 自动策略：V4L2/UVC 丢 0 帧，MIPI/GStreamer 自动丢弃前 25 帧或最多 `1500ms`，以 `steady_clock` 限界防阻塞）。2026-11-30 板端实测 `/dev/video62`（`1280×720 NV12`）：`Camera AE warmup dropped 25 frames in 802ms`，首帧抓拍 `imx415_warmup_snap_init.jpg` 即清晰明亮、无暗部噪点，4 秒稳定处理 `119` 帧（~30 FPS、`dropped=1`）。

### `ISS-007`｜RK3588 USB Wi-Fi 空闲休眠导致 SSH/SCP 超时假死（🟡 已规避）
- **现象**：RK3588 空闲一段时间后，USB Wi-Fi 网卡进入省电休眠状态，上位机直接发起 `ssh`/`scp` 会长时间卡死直至 TCP 超时。
- **根因**：USB 无线网卡驱动在空闲时段触发省电/链路低功耗挂起，外部入向 SYN 包易丢弃，必须由板端主动发起出向包或保持有线带外通道唤醒。
- **当前处理与运维规范**：建立带外有线运维闭环——① 保留 Windows `COM8`（`1500000 bps` 8N1）有线串口作为永不断连的带外通道（**严禁向 `COM8` 发送含 `fiq` 字样字符串**，防止触发 Rockchip FIQ 调试器）；② `ssh`/`scp` 前先经 `COM8` 发送 `ping -c 2 -W 1 192.168.1.1` 唤醒网卡；③ 所有远程调用强制加双层超时（SSH `-o BatchMode=yes -o ConnectTimeout=6 -o ServerAliveInterval=12` + 板端命令 `timeout` 包装），彻底消除脚本无界挂起。

### `ISS-008`｜`PosixSerialTransport` 缺低速标准波特率、俯拍伺服 `x_sign` 反向与实灯负载断触（🟢 已根治）
- **现象**：① 接入 `LCUS-1` USB 继电器（`/dev/ttyUSB1`，CH340，`9600 bps` 8N1）时，`PosixSerialTransport::open()` 因 `toTermiosBaud` 仅映射 `115200~1500000` 返回 `kInvalidArg`；② 首次真机闭环试跑（默认 `--x-sign 1.0`）时，机械臂在书本位于画面上方（`dy=-0.564`）时反向缩回（`X: 220 → 85`），导致书本移出视野上沿；③ 串口回执 `A0 01 01 A2` 已通且继电器红灯/吸合声正常，但复核 IMX415 全局视角发现夹爪前端 LED 灯珠未亮，经现场排查定位为负载侧接线断触。
- **根因**：① `toTermiosBaud` 遗漏 `9600/19200/38400/57600` 等低速外设标准波特率；② 腕部相机在 `Pitch=-45°` 俯拍伴读姿态（`--rotate 0`）下，画面上沿（`dy < 0`）对应机械臂前伸方向（`+X`），故 `raw_dx = x_sign * kp_x * dy_norm` 需要 `x_sign = -1.0` 才能负负得正前伸居中；③ `LCUS-1` 负载侧线缆断触导致干接点闭合后灯盘未得电。
- **处理与实测验证**：① 在 [posix_serial_transport.cpp](../src/hal/posix_serial_transport.cpp) 补齐 `B9600/B19200/B38400/B57600` 并在 [test_lcus_relay_light.cpp](../tests/hal/test_lcus_relay_light.cpp) 增加 `H03_PosixSerialAcceptsStandardBaudrates` 校验，WSL 三矩阵（ASan/TSan/Release）与 RK3588 均 **12/12 全绿**；② 将 [luma_brain_demo.cpp](../tools/luma_brain_demo.cpp) 默认 `x_sign` 校准为 `-1.0f`；③ 修复负载断触后，以默认参数执行 `--execute --assume-person --auto-search --relay-serial /dev/ttyUSB1` 一次跑通完整物理闭环（`initial=OFF` → 寻书观察 → `[RELAY] -> ON` 点亮真实暖光 LED 灯盘 → **22 步**伺服居中：`X: 270.0 → 400.0`，`Y: -22.0 → -8.1`，`dx: -0.070 → -0.024` 进死区，`dy: -0.255 → -0.154`，受 `SafetyGuard x_max=400mm` 保护，`book 0.66`，`dropped=0`），并经 IMX415 同位姿实拍验证开灯（灯盘耀眼发光）vs 关灯（灯珠彻底熄灭）。
