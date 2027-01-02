# Luma 开发工程问题台账（`dev-issues.md`）

> **维护规范**：开发调试、构建、算法与真机联调中遇到的真实阻塞问题、硬件/模型限制与工程坑点，统一按 `ISS-NNN` 编号简明追加至本台账，便于后续复盘与系统性调整。
> 状态标识：`🔴 未解决` ｜ `🟡 已规避` ｜ `🟢 已根治`
> 解决并提炼出通用准则/面试讲法后，同步沉淀至 [coding-standards.md](coding-standards.md)（`CS-NNN`）或求职工作区痛点库（`PP-NNN`）。
> **上游 PR 评估**：凡调试中涉及修改上游库源码或在业务层写 workaround 绕过上游行为的条目，须补充一行 `上游 PR 评估`（标注 `待排查复现` / `已提交 PR` / `闭源不可提` / `纯硬件特例`），并按 4 项门禁判断：① 根因属上游通用路径而非私有特例；② 上游开源且活跃；③ 可构造脱离本机硬件的最小复现与单测；④ 改动聚焦且不破坏兼容性。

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
| `ISS-009` | 2026-11-30 | `hal/perception` | 🟡 已规避 | RK3588 `ES8388` 驱动将 `0x17` 设为 `0x1c` 致放音倍频刺耳噪音、默认关外放、仅左声道有麦与近场串扰 | Stage 1 频谱实证 + Stage 2/3 自动写 `0x17=0x18`/`L` 抽取/半双工门控（`CS-009` / `PP-007`） |
| `ISS-010` | 2026-11-30 | `hal/perception` | 🟢 已根治 | ALSA 采集 `PREPARED` 空等超时、连播 `drain()` 后 `SETUP/-EBADFD` 与 DAPM 自动关功放及 KWS 声学标定 | `CS-009` / `PP-007`（Exp 1–4 实测全过：3/3 召回、0 自激、0 XRUN、`VmHWM=380.4 MiB`） |
| `ISS-011` | 2026-12-01 | `hal` | 🟢 已根治 | RK3588 冷重启后喇叭仅“滴”一声无语音、麦克风全零/单极性失真（`snd_ctl` 命名错配 + `i2c-7` `-ENXIO` 丢写致 `0x08=0x80`/`0x04=0xc0`/`0x0c=0x06`） | [alsa_audio_device.cpp](../src/hal/alsa_audio_device.cpp) 全双工读回校验自愈 + 死 ADC 看门狗 |
| `ISS-012` | 2026-12-01 | `execution/hal` | 🟢 已根治 | `vits-melo-tts-zh_en` 中英混读 `"我是 Luma"` 子句坍塌为 `-77dB` 静音 + 热路径 `i2c_fix_count=414` 欠载环 + 3.5mm 耳机麦接右声道 `Headset Mic` 与板载左声道 `Main Mic` 物理分离 | `normalizeTtsTextForZhEn()` + `applyFastPlaybackLock()` 3-pass 无阻塞锁 + 双摄端到端闭环实测 |
| `ISS-013` | 2026-12-01 | `hal/skills` | 🟢 已根治 | 长跑多轮后 TTS 静默与伴读态暖光反光误判离席关灯 | `AlsaAudioDevice` 关键 6 寄存器强校验 + `AsyncTtsSpeaker` 重试 + 书本优先双阈值滞回 |
| `ISS-014` | 2026-12-05 | `perception/execution/mech` | 🟡 已规避 | 桌面抓取真机三联坑：① 同 USB 2.0 控制器双 UVC 触发 `-ENOSPC (-28)`；② 斜拍 2D 单应性取 BBox 中心引发 25~45mm 高度视差；③ 抬臂指令出现 `ID2` 少抬 `25°~35°`（`ΔZ=-84~150mm`，待核实为前端负载力矩下垂或舵机发热） | `DualCameraMux` 分时复用 + `--anchor bottom` 瓶底锚点 + `luma_pick_demo` 到位闭环下垂熔断 |
| `ISS-015` | 2026-12-07 | `algo/safety/mech` | 🟡 已规避 | 伴读高频伺服（12.5Hz）叠加 `X=340mm` 大悬臂烤热肩部 `ID2` 触发热保护断力跌落，暴露开环围栏与物理无刹车失效边界 | `luma_brain_demo` 改「到位锁死 + 人手暂停 + `R≤250mm` 低力矩区 + 腕部 `Pitch` 远距投光」 |
| `ISS-016` | 2026-12-08 | `perception/hal/tools` | 🟢 已根治 | 橙色喷雾瓶端到端抓取三联实测坑：① 全局俯拍被 COCO 检成 `cup`/`bottle` 且腕眼近距顶拍失检；② 腕眼左侧桌外暖色木地板触发 HSV 误吸；③ 全局 UVC（`1.4.2`）与 NexArm CH340（`1.4.1`, `1Mbps`）同 Hub 并发致 `0x08` 静默丢包 | `luma_pick_demo` 增 `--wrist-detector auto`（HSV 橙瓶 + 人手/木地板边缘抑制）、发指令前释放全局 UVC + 闭环读回一次重试，跑通 13 态全闭环 `tidied=1` |
| `ISS-017` | 2026-12-15 | `hal/perception/execution` | 🟢 已根治 | 聆构 R1 六麦 DOA 接入与 `0x33` 底座微动三联坑：① R329 内核 ASCII 日志污染 `/dev/ttyUSB2` 且 `wakeup_keywords` 阈值传数字会卡死硬件；② `AlsaAudioDevice` 原对非 ES8388 USB 声卡也写 ES8388 `snd_ctl`；③ NexArm `0x33` 卸力态不自动上电且 `0x3D/0x33` 异步广播运动前 `0x0B` 帧堵在 RX FIFO 致读回误判 | `udev` `devpath` 固定软链 + `LinggouFrameParser` 滑动同步 + `AlsaAudioDevice` 声卡名隔离 + `ITransport::flushInput()` + `setTorque(true)`，跑通“你好露玛”全链路真机微动与 `luma-audiod` UDS 联调 |
| `ISS-018` | 2026-12-15 | `algo/execution/app` | 🟢 已根治 | 全栈 DOA 标定与实机大角转向闭环：NexArm `0x33` 爬坡限速（`~10~15°/s`）致大角读回误判 + R1 阵列高强度探测偶发静默 | 圆周均值标定（`doa_calibration.cfg`）+ 进度感知 `0x0B` 轮询 + `R≤250mm` 低力矩护栏，单/四进程真机转向闭环全通 |
| `ISS-019` | 2026-12-30 | `perception/skills/tools` | 🟢 已根治 | 双瓶桌面整理（橙瓶+蓝瓶）无人值守实机四联坑：① COCO 俯拍漏检蓝瓶且键盘浅蓝键帽 HSV 与蓝瓶高度重叠；② 腕眼左侧桌外木地板宽度超 `35%` 穿透过滤、顶部桌沿橙瓶与木地板连通；③ 旧单应性基座漂移 `~88mm` 且 `R≈376mm` 抬至 `Z=220mm` 触 IK 顶限；④ 两瓶互换/自阻挡与 Wi-Fi 休眠断链 | 抽离共享 `DeskBottleDetector`（YOLO `keyboard/person` 掩码 + 顶沿 `v<0.24` 屏蔽 + 腕眼锁色防串瓶）+ `PickPlaceSkill` 快照读写/标签归位/暂存位解死锁 + 4 点自主重标（`rms=0.00mm`）+ `transit_z=205mm` + `COM8` 带外保活监控，无人值守跑通「快照→摆乱→还原初始→默认模样→互换防撞→还原初始」全闭环 |
| `ISS-020` | 2026-12-30 | `skills/perception` | 🔴 未解决 | 抓取位姿精度、避碰轨迹规划与放置后二次检查/倾倒恢复机制缺失 | GitHub `#21` |
| `ISS-021` | 2027-01-01 | `core/app/host` | 🟢 已根治 | V4 跨机真机联调双坑：① 主机 Unix `Date.now()` 与 RK3588 `steadyNowMs()` 时钟域错位致 `spotlight_point` `ttl_ms` 租约永不过期；② 冷开 UVC `snap_camera` 实测 `2.3–5.6s` 超默认 `2s` RPC 超时 | `tcp_json_bridge.cpp` / `embodied_tool_router.cpp` / `verify-board.ts` |
| `ISS-022` | 2027-01-02 | `perception/app/host` | 🟢 已根治 | V4 Step 1 聆构 R1 端云全双工音频与 `MOSS-Live` 控臂闭环五联坑：USB 2.0 `EHCI 480M → OHCI 12M` 降级与异常 UVC `5-1.4.2` 争用、R1 `setBeam` 锁波束与 UAC 分片超时、缺 ARM64 `AEC3` 外放自打断、`900ms` 串口读回阻塞 `20ms` ALSA 及 `api.moss.cn` 线上契约差异 | `CS-011` / `PP-010`（Issue `#34`） |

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

### `ISS-009`｜RK3588 `ES8388` `0x17=0x1c` 格式错位噪音、默认闭喇叭与单边左声道拾音（🟡 已规避）
- **现象与实测根因**：
  1. **扬声器全频段刺耳噪音主因（闭环 FFT 实锤）**：Linux 6.1.141 `ES8323` 驱动在每次 `hw_params` 准备播放时将 `7-0011` 寄存器 `0x17 (DACCONTROL1)` 设为 **`0x1c`**（`DACWL=011` 16-bit 但 `DACFORMAT=10` Right-Justified 而非 `00` I²S），导致 16-bit I²S 符号位/字长错位，输入 `800 Hz` 纯正弦被扭曲成 **`1600 Hz (96.1%)`** 满幅倍频噪音（`-35.0 dB`），即使把音量降到 `-48 dB` 仍刺耳；`S24_LE` 同样被扭曲为 `1800 Hz (99.0%)`。播音期间通过 `/dev/i2c-7` 将 `0x17` 修正为 **`0x18`**（标准 16-bit I²S）后，`1600 Hz` 失真瞬间消失（底噪降 `22.4 dB` 还原纯 `800 Hz`）；随后复测 C 大调音乐盒琶音 4 音精准还原（`530/1040`、`665/1325`、`785/1565`、`1040/2090 Hz`），标准人声 `Front_Center` 录得清晰 `+14.7 dB` 语音频段包络（`clip=0`）；
  2. **声卡编号与偶发 I2C `-ENXIO`**：`rockchip-es8388` 位于 **`card 1`**（`card 0` 为只录 `rockchiphdmiin`）；`wireplumber` 仅占 `controlC1..3` 不锁 PCM；`7-0011` 在 `i2c-7` 启停期间偶发返回 `-6 (-ENXIO)`；
  3. **出厂默认闭喇叭**：`'Headphone Jack'` 为 `on` 导致 `'Speaker'` 与 `'spk switch'` 默认均为 `off`，须显式开启，舒适音量档为 `Output 1/2 = 22`（`0x17=0x18` 消噪后）或 `12~18`、`PCM = 176~186`、`3D Mode = 'No 3D  '`；
  4. **单边左声道拾音与近场串扰**：`hw:CARD=rockchipes8388,DEV=0` 原生仅支持 `2ch (8~96kHz, S16_LE/S24_LE)`，板载咪头仅接 **左声道 `L`**（默认增益下 `L=-66.56 dBFS` vs `R=-89.46 dBFS`）；`Left Channel=6 (+18 dB)` 下 48kHz 稳态底噪 `-59.13 dBFS`、`dc=-2.44`，`--period-size=960 --buffer-size=3840`（20ms）5s 采音 **240000 帧、0 XRUN**（冷启动零帧窗在 48kHz 下为 `69.83ms`、16kHz 下为 `~200ms`）；全双工播放时左声道回采抬升 `+15~38 dB`；
  5. **生态缺口**：板端与 WSL 均缺 `libasound2-dev`（`/usr/include/alsa/asoundlib.h`），板端缺离线 `sherpa-onnx` / `piper`。
- **工程规避基线**：① 统一使用 `hw:CARD=rockchipes8388,DEV=0`（`48kHz 2ch S16_LE`）打开双工，播放由 `AlsaAudioDevice` 在 `snd_pcm_prepare()` 后通过 `/dev/i2c-7`（`0x11`）写入 `0x17 = 0x18` 同步通过 `snd_ctl` 自动置位 `'Speaker'`/`'spk switch'`；② 拾音抽取左声道 `L` 并做 `48k→16k` 降采样、丢弃首 `~250ms` 启动窗；③ Stage 3 已落地播报期半双工静音门控与 `300ms` 尾音消散冷却窗，实测邻近喇叭场景自激清零。
- **上游 PR 评估**：`闭源不可提 / 板级特例`（2026-12-06 核查收口：ES8388 与 ES8323 在 `0x17`/`0x0c` 位域一致，主线 `es8328.c`/`es8323.c` 及公开 Rockchip/Armbian/Radxa 6.1 BSP 源码均写 `0x18` 不会写 `0x1c`；正点原子 ATK-DLRK3588 `6.1.141` 内核源码闭源且 `rockchip-linux/kernel` 为只读镜像；`i2c-7` `-ENXIO` 属板级共享总线电气特例且 Linux I²C 规范禁止对 NACK 自动重试，保留用户态自愈）。

### `ISS-010`｜ALSA 全双工状态机隐式卡死、DAPM 自动闭喇叭与端侧 KWS 声学标定（🟢 已根治）
- **现象与真机排查根因**：
  1. **采集流 `PREPARED` 空等超时**：`AlsaAudioDevice::open()` 仅调 `snd_pcm_prepare()`；对 `SND_PCM_STATE_PREPARED` 态录音句柄直接 `snd_pcm_wait()` 不会自动启动 DMA 采集而持续超时。须在 `readFrames()` 检测到 `SND_PCM_STATE_PREPARED` 时显式调用 `snd_pcm_start()`；
  2. **连播 `drain()` 后 `-EBADFD` 与 DAPM 自动关功放**：`AsyncTtsSpeaker` 在 `close_when_idle=false` 连续播报时，每次 `drain()` 使 ALSA 流退回 `SND_PCM_STATE_SETUP`，导致下一句 `snd_pcm_writei()` 返回 `-EBADFD`；且 Rockchip ES8388 内核 DAPM 在 `snd_pcm_drain()` / `snd_pcm_close()` 后会自动将混音器 `'spk switch'` 翻回 `[off]`，导致后续语音全部静音（回采峰值从 `-22 dBFS` 骤降至 `-46 dBFS` 底噪）；
  3. **KWS 模型选型、拼音声调与 TTS 增益标定**：① 旧版 `wenetspeech-3.3M-2024-01-01-mobile` 在默认 `score=1.5, thresh=0.25` 下即使直喂清晰 TTS WAV 也漏检，改用 `sherpa-onnx-kws-zipformer-zh-en-3M-2025-12-20`（`chunk-8-left-64` FP32，`max_active_paths=8, score=3.5, threshold=0.05`）并修正“续”拼音后召回大幅跃升；② 单 keyword 过高 `:score` 偏置（`:4.5`）在窄波束下会饿死其余词；3 音节短词（如“停下来”）在房间混响下置信度偏低，采用 4 音节高区分度指令（`你好小智` / `关闭台灯` / `恢复伴读`）并针对 `vits-melo-tts-zh_en` 原始峰值偏低（`0.11~0.16`）将默认 `tts_gain` 校为 `1.2`（仍无削顶）。
- **处理与实测验证**：在 [alsa_audio_device.cpp](../src/hal/alsa_audio_device.cpp) 补齐 `readFrames()` `snd_pcm_start()`、`writeFrames()` `SETUP/-EBADFD` 重准备及 `snd_ctl` 自动置位 `'Speaker'`/`'spk switch'`；升级 FP32 `chunk-8` KWS 默认参数并在 RK3588 真机完成 4 项实证（Exp 1 静噪 10s `0` 误触发 `0 XRUN`；Exp 2 闭环召回 `3/3` `0` 音频错误；Exp 3 半双工 A/B 证伪关门控 `2` 次自激 vs 开门控 `0` 自激、`267840` 帧排空 `0 XRUN`、冷却后自动恢复，`411.6 MiB`；Exp 4 `luma_brain_demo` 同进程 RKNPU + TTS + KWS 实测 `scenes=430, dropped=0, kws_triggers=2, kws_xruns=0, VmHWM=380.4 MiB`）。

### `ISS-011`｜RK3588 冷重启后喇叭仅“滴”一声无声、麦克风全零或单极性失真（🟢 已根治）
- **现象**：用户作为第一位实操者在板子冷重启后按 [demo-guide.md](./demo-guide.md) 跑音频探针，出现：① 扬声器只“滴”一声功放上电响、无任何语音；② 麦克风持续采到全零（`-96.0 / -180.0 dBFS`）或极微弱单极性垃圾（`min=0, max=31`, `-88.9 dBFS`），无法触发 KWS。
- **硅片级实测根因（3 重叠加）**：
  1. **ALSA 底层控制名错配**：Simple Mixer `'Speaker'` 在底层 `snd_ctl` 的真实名称是 **`"Speaker Switch"`**（不是 `"Speaker"`），导致原 `setBoolCtl("Speaker", 1)` 静默失败，而 `"spk switch"` 生效（打开功放产生“滴”一声），DAC 路径仍停在 `'Headphone Switch'=1, 'Speaker Switch'=0`；
  2. **`i2c-7` 约 25% 偶发 `-ENXIO (-6)` NACK 丢写**：`ES8388 (7-0011)` 与 `IMX415 (7-001a)` 共享 `i2c-7`，内核 `ES8323` 驱动单次 I2C 写无重试（`dmesg` 实证 `0x02/0x03/0x04/0x08/0x0c/0x17` 频繁报 `-6`），使芯片冷启动后滞留在 **`0x08=0x80`（I²S Master 模式，与 RK3588 I2S0 时钟冲突致录音全零）**、**`0x04=0xc0`（DAC 断电）**、**`0x03=0x09`（MICBIAS 关闭）**、**`0x0c=0x06`（ADC 误入 20-bit DSP 模式，符号位错位致 `min=0, max=31`）**；
  3. **全双工并发写覆写**：播音开启 `hw_params` 时内核驱动会顺带写乱共享寄存器 `0x03/0x08/0x0c`，而此前 `applyEs8388I2cFix()` 在 `kCapture` 方向直接跳过，且 `readFrames()` 无死 ADC 检测。
- **根治方案与冷启动模拟实证**：
  - 在 [alsa_audio_device.cpp](../src/hal/alsa_audio_device.cpp) 落地：**①** 修正精确 `snd_ctl` 控制名（`"Headphone Switch"=0`、`"Speaker Switch"=1`、`"spk switch"=1`、`"Main Mic Switch"=1`、`"Capture Mute"=0`、`"Left Channel Capture Volume"=6`）；**②** 引入全局互斥锁保护的读前检查 + 读回校验重试 `writeEs8388RegVerified()`，在播音与录音启流/运行沿同步锁死全双工寄存器基线（`0x08=0x00`、`0x03=0x00`、`0x04=0x3c`、`0x09=0x66`、`0x0a=0xf8`、`0x0b=0x82`、`0x0c=0x0c`、`0x0d=0x02`、`0x10/0x11/0x16=0x00`、`0x17=0x18`、`0x18/0x19=0x02`、`0x02=0x00`，仅录音启流执行 `0x02: 0x55→0x00` 复位状态机）；**③** 在 `readFrames()` 加入死 ADC 看门狗（连续 8 个 20ms 分片出现 `min>=0 && max<=32` 全零或单极性异常自动自愈，1s 限频）。
  - **实机验证**：人工将混音器全部破坏回冷启动状态（`Headphone on, Speaker off, spk switch off, Left Channel 0`）后直接运行程序，零人工 `amixer` 干预即自动恢复 `rms=-51.4 dBFS`（`0 XRUN`）与全双工大音量人声回采（`peak_rms=-11.1 dBFS`、`audio_err=0`）。

### `ISS-012`｜MeloTTS 中英混句静音坍塌、热路径欠载环与 3.5mm 耳机麦物理路由差异（🟢 已根治）
- **现象与根因**：
  1. **TTS 丢掉 `"我是 Luma"`**：对 `vits-melo-tts-zh_en` 合成波形按 0.25s 分箱能量实测，发现虽然 `lexicon.txt` 含小写 `luma`，但中文句中短混排子句 `"我是 Luma，"` 在 ONNX 合成端直接坍塌为 **`-77 dB` 纯静音**（整句缩短 `0.6s`：`3.42s` vs 纯中文 `"我是露玛"` `4.01s`）；
  2. **播音热路径 `i2c_fix_count=414` 欠载环**：在 `writeFrames()` 内调用含 `snd_ctl` 与 15 寄存器读写的完整 `applyEs8388I2cFix()`，超过 80ms ALSA 缓冲触发 `-EPIPE` 自我放大；
  3. **3.5mm 耳机麦无响应**：RK3588 设备树 `rockchip,audio-routing` 将 `Main Mic`（板载硅麦）接 `LINPUT`（左声道），而 `Headset Mic`（3.5mm 耳机麦）接 `RINPUT`（右声道且默认关）；接入 3.5mm 耳机后对着耳机麦说话不会被左声道板载麦采集。
- **根治与实测验收**：
  - 在 [tts_engine.cpp](../src/execution/tts_engine.cpp) / [sherpa_tts_engine.cpp](../src/execution/sherpa_tts_engine.cpp) 新增 `normalizeTtsTextForZhEn()`（中文语境整词 `"Luma"`→`"露玛"`，英文语境保持原词，新增单测 `T05`），实测 `"你好，我是 Luma..."` 完整输出 **`4008 ms`** 无丢句；
  - 在 [alsa_audio_device.cpp](../src/hal/alsa_audio_device.cpp) 拆分冷启动全量自愈与热路径 3 寄存器 `applyFastPlaybackLock()`（零 `sleep`、播放缓冲扩至 `160ms`、静音前导 `120ms`），`i2c_fix_count` 从 **`414 → 2`**（0 欠载），800Hz 闭环 FFT 实证纯 **`800 Hz (1.00)`** 零失真，`你好露玛`（`2051ms`）与 `恢复伴读`（`2406ms`）声学回环均命中；
  - 落地 `GlobalHandEyeMapper`（[global_hand_eye.cpp](../src/algo/global_hand_eye.cpp)）、`evaluateLightChange()`（[scene_builder.cpp](../src/perception/scene_builder.cpp)）与 [luma_brain_demo.cpp](../tools/luma_brain_demo.cpp) **一脑双摄双核 NPU（Core 0 腕部 + Core 1 全局）+ 模拟唤醒 + 客观全局验灯**；RK3588 真机 `--execute` 30s 全闭环实测一次通过：初始折叠态 0 书 → 唤醒寻书 → 腕部锁定（`book 0.77`）→ 开真灯 + 播报 → 全局眼确认亮灯（`p95: 149→195, delta=+46, confirmed=YES`）→ 12 步伺服居中（`X: 220→344.1, dx: +0.206→+0.027`）→ 6s 后关灯归位 → 全局眼确认灯灭（`p95_drop=49, confirmed_off=YES`）。
- **上游 PR 评估**：`不提 PR（模型导出固有限制）`（2026-12-06 核查收口：板端为最新 `sherpa-onnx v2.0.3`，`melo-tts-lexicon.cc` 已统一 `ToLowerCase` 且 `lexicon.txt` 含 `luma` 全部合法音素，非 C++ 前端大小写/OOV Bug；真正根因是 `scripts/melo-tts/export-onnx.py` 硬编码零 BERT 特征叠加 `#1186` 逗号低延迟切句导致的短中英混排模型权重坍塌，保留业务层 `normalizeTtsTextForZhEn()` 规避；另在源码审计中发现并提交独立 Bug 修复 PR `k2-fsa/sherpa-onnx#4411`：`MeloTtsLexicon`/`CharacterLexicon` 标点归一化结果 `s` 未传入 `SplitUtf8`）。

### `ISS-013`｜长跑多轮后 TTS 静默与伴读态暖光反光误判离席关灯（🟢 已根治）
- **现象与根因**：
  1. **多轮运行后 TTS 无声（机械臂与灯仍正常）**：`AsyncTtsSpeaker` 默认 `close_when_idle=true`，每轮播报后关闭 ALSA，下轮重新 `open()` 时 `applyEs8388I2cFix()` 要求 15 个 ES8388 寄存器（含 10 个录音共享寄存器）全部通过 `i2c-7` 校验；当全局眼 IMX415 持续占用 `i2c-7` 引发偶发 `-ENXIO` 时，任一非关键录音寄存器失败就会让播音 `open()` 直接返回 `kIoError` 且无重试，导致该轮语音被静默吞掉；
  2. **看书中易误判离席关灯**：`ReadingAssistConfig` 原默认 `book_lost_confirm_ms=5000` 且在 `kIlluminatingTrack` 仍无条件校验 `person_lost_confirm_ms=8000`；实机开暖光灯后反光与翻页遮挡易将腕部 `book` 置信度瞬时拉低至 `0.20~0.30`，叠加腕部近景看不到全身 `person`，导致看书途中频繁退回关灯。
- **根治方案**：
  - **音频长跑自愈**：[alsa_audio_device.cpp](../src/hal/alsa_audio_device.cpp) 播音 `open()` 仅对 6 个关键播音寄存器（`0x08/0x17/0x18/0x19/0x04/0x02`）执行 25 次强校验，共享录音寄存器改为尽力自愈不阻断播音；热路径 `applyFastPlaybackLock()` 增加 `0x19=0x02` 解静音保护；[tts_engine.cpp](../src/execution/tts_engine.cpp) 为 `open()` 增加 3 次×60ms 瞬态重试并在写失败时主动关闭旧句柄（新增单测 `T06`），[luma_brain_demo.cpp](../tools/luma_brain_demo.cpp) 在 `[SUMMARY]` 输出 `tts_spoken/tts_err` 可观测指标。
  - **书本优先 + 滞回防眩光**：[reading_assist_sm.hpp](../include/luma/skills/reading_assist_sm.hpp) / [reading_assist_sm.cpp](../src/skills/reading_assist_sm.cpp) 默认 `require_person_during_tracking=false`、`book_lost_confirm_ms=18000`（见书即保灯、合书 18s 或语音指令才退场，新增单测 `R09`）；[luma_brain_demo.cpp](../tools/luma_brain_demo.cpp) 新增 `--track-conf`（默认 `0.18`）与 `--book-lost-ms`（默认 `18000`），进入 `kIlluminatingTrack` 后对 `book` 实施双阈值施密特滞回（入场 `0.30` / 维持 `0.18`）。

### `ISS-014`｜桌面抓取真机三联坑：双 UVC `-ENOSPC`、斜拍高度视差与 `ID2` 过温降扭（🟡 已规避）
- **现象与实测根因**：
  1. **双 USB 摄像头同总线 `-ENOSPC (-28)`**：新增俯拍摄像头 `/dev/video83`（1080P UVC）与腕部 `/dev/video81`（YUYV-only UVC）挂在同一 USB 2.0 控制器（`fc880000.usb`），同开流式采集触发内核 `uvcvideo: Failed to submit URB 0 (-28)`；
  2. **斜拍 2D 单应性 3D 高度视差**：在 ~45° 俯拍下，高 15cm 喷雾瓶的 YOLO 框中心 `(cx, cy)` 位于瓶身半高，投影到 `Z=0` 桌面平面产生 25~45mm 径向偏移；
  3. **抬臂阶段 `ID2` 位置滞后（原因待核实）**：同一指令 `(190, 0/50, 150, -30°)` 在「从高位下放」时 `ID2=2087 / Z=135mm`，在「从低位上抬」时 `ID2=1813 / Z=51mm`（`ID3/ID4` 脉冲一致，唯独 `ID2` 少抬 `274` 脉冲 ≈ `24°`），导致高位越障指令滞留低空引发碰瓶。用户反馈 `ID2` 无异常发热（仅另一总线舵机发烫）且系手动关电，**疑似与前端相机+灯盘悬臂自重导致上抬力矩不足/背隙有关，待重新上电后实测核实**。
- **工程修复**：
  - 在 [luma_pick_demo.cpp](../tools/luma_pick_demo.cpp) 落地 **`DualCameraMux` 自动分时复用**（`kScanningGlobal` 与 `kAligningWrist` 互斥切换，`125~352ms`，彻底消除 `-28`）、**`--anchor bottom`（`y1 + 0.92*(y2-y1)` 瓶底贴桌锚点）**消除斜拍高度视差，以及 **运动到位闭环下垂熔断**（`|ΔZ|>40mm` 或 `|ΔPitch|>15°` 立刻中止并告警 `ID2` 过载）；
  - 将作业与标定包络收紧至低力矩舒适区 `X ∈ [160, 260] mm`，间隙及时回位/卸力防止 `ID2` 持续悬臂发热。

### `ISS-015`｜伴读高频视觉伺服叠加 `X=340mm` 大悬臂致肩部 `ID2` 过热断力跌落与 HRI 交互重构（🟡 已规避）
- **现象与日志实证**：
  1. 2026-12-07 实机伴读连续运行约 4 分钟期间，软件下发指令全程保持 `Z=320.0mm`，但肩部舵机 `ID2` 严重发热并突然泄力，导致整条机械臂在重力下自由落体砸到桌面人手；同时持续微动也带来明显心理惊吓。
  2. 回溯实时日志定位出 4 重叠加根因：① 冷启动初始位姿 `X=500` 超围栏曾误退回过近过陡位姿 `(180,20,250,-65°)` 丢书；② 伴读伺服原采用 `conf_thresh=0.30` 与开灯态滞回 `0.18` 脱节，且 `X>375mm` 超出 NexArm 物理逆解极限引发固件静默丢包与软硬件位姿脱节；③ 放宽至 `R=345mm` 后叠加过紧死区 `--deadband 0.06` 触发了 12.5 Hz 极限环拉锯（4 分钟发 800+ 次微调）；④ 消费级无刹车总线舵机在 `X≈340mm` 大悬臂长期满载下触发热保护切断力矩，而开环 `SafetyGuard` 仅校验下发目标坐标，无法兜底硬件泄力自由落体。
- **架构与交互重构（[luma_brain_demo.cpp](../tools/luma_brain_demo.cpp)）**：
  - **1) 到位即锁死（Settle & Lock）+ 人手避让门禁**：居中稳定 `450ms` 或单次对齐达硬上限 `3.5s` 立即锁定进入静默伴读（零电机指令、零微抖）；腕部相机检出近景 `person`（人手）立即硬暂停一切伺服动作；仅在无手遮挡且书本明显位移（`>28%`）并稳定静止 `2.0s` 后，才以极慢速（`800ms`）重定位一次并再次锁死；
  - **2) 低力矩舒适区 + 腕部俯仰远距投光**：将伴读与巡检包络收紧至低力矩区（`X ≤ 240mm, R ≤ 250mm, Z ∈ [230, 290]mm`），显著降低肩部 `ID2` 重力力矩；当书本偏远触及前伸上限时，不再拉长大臂，改由轻负载腕部俯仰舵机 `ID4` 将灯头 `Pitch` 从 `-45°` 平滑前扬至 `-20°` 延伸照明覆盖距离；
  - **3) 硬件边界沉淀**：纯软件围栏无法替无刹车舵机兜底热泄力；长期悬停人手上方需物理层轻量化/自锁或重力平衡结构配合，后续再按需补充闭环下垂看门狗（`getCurrentState()` `Z` 偏差预警软着陆）。

### `ISS-016`｜桌面抓取端到端真机三联坑：顶拍域盲区、桌外木地板 HSV 干扰与同 USB Hub 串口丢包（🟢 已根治）
- **现象与实测根因**：
  1. **COCO 顶拍域盲区**：全局 1080P UVC（`/dev/video83`）将桌面橙色喷雾瓶交替检为 `cup`（0.33~0.58）与 `bottle`（0.16~0.35）；而腕部相机（`/dev/video81`）在 `Z=205mm, Pitch=-65°~-75°` 顶拍距离下，通用 `yolov8.rknn` 将瓶顶误判为 `toilet` 或返回 `0` 检出，且原 `SceneBuilder::buildTargetOffset` 仅支持单标签字符串，无法匹配 `bottle,cup` 多标签列表；
  2. **桌外木地板暖色干扰**：腕眼俯拍左侧露出的桌下暖色木地板落入橙色 HSV 区间（`H∈[6,24]`），若仅按最大面积取连通域会把 IBVS 目标拉偏至左边缘；
  3. **同 USB 2.0 Hub 并发致 NexArm `0x08` 静默丢包**：`/dev/ttyUSB0`（NexArm `1Mbps`, `fc880000.usb-1.4.1`）与 `/dev/video83`（`1.4.2`）挂在同一 USB Hub；`kScanningGlobal` 刚打开 `/dev/video83` 后直接发 `kApproachingCoarse` 运动帧时，偶发出现机械臂原地不动（被闭环读回看门狗拦截 `|dZ|=74mm, |dPitch|=32.6°`），而关闭 `/dev/video83` 或重发一次立即 100% 到位。
- **工程根治与全闭环实测（[luma_pick_demo.cpp](../tools/luma_pick_demo.cpp)）**：
  - **1) 多标签匹配 + 腕眼混合检测（`--wrist-detector auto`）**：修复腕眼多标签匹配，新增 `detectOrangeBottleWrist()`（`H∈[6,24], S∈[52,195], V≥138` 过滤暗木地板、剔除左边界细长条与 YOLO `person` 人手框、按 `area/(1+3*dist)` 中心加权），并开放 `--align-dx/--align-dy/--max-objects`；
  - **2) USB 互斥防争用 + 运动闭环一次重试**：`execute` 模式每次发 `moveToPose()` 前先释放 `gcap` 腾出 Hub 带宽，读回若检测到 `|dZ|>50mm` 或 `|dPitch|>22°` 自动重发一次（仍超 `85mm/28°` 再触发熔断）；
  - **3) 13 态全自主实抓验收（2026-12-08）**：重标定 `desk_homography.cfg`（`rms=0.00mm`, `projective`，实测 `(335.7, 10.0mm)` 误差 `<1mm`），执行 `luma_pick_demo --mode execute --execute` 一气呵成跑通 **`kScanningGlobal → kApproachingCoarse → kAligningWrist（2 步 IBVS 闭环收敛 `Y: 18.6→14.9→11.5`, `dx: 0.106→0.062`, 3 帧稳定锁死）→ kPreGraspOffset → kDescending (Z=138mm) → kClosingClaw (实测咬合 Claw=-9.0°) → kLifting (Z=203mm) → kMovingToDrop (272,5) → kPlacing → kReleasingClaw → kRetracting → kReturningHome`**，最终 `tidied=1, retries=0, skipped=0`，全局/腕眼双抓拍实证喷雾瓶平稳落位直立；WSL（Release/ASan）与 RK3588 原生 `22/22` 单测全绿。

### `ISS-017`｜聆构 R1 六麦 DOA 串口接入与 NexArm `0x33` 底座单舵机微动三联实测坑（🟢 已根治）
- **现象与实测根因**：
  1. **三路 CH340 漂移 + R329 ASCII 日志污染 + 唤醒词阈值陷阱**：NexArm（`1.4.1`）、LCUS-1（`1.4.3`）与聆构 R1 DOA（`1.4.4.3`）均为 `1a86:7523` 无独立序列号；R1 控制串口混入 R329 内核 ASCII 日志（如 `handle_ep0`）；且厂商 `0x05 wakeup_keywords` 要求 `threshold` 必须序列化为 JSON 字符串（`"500"~"1500"`），传整数会导致 R329 卡死，写入后需断电重上电生效；
  2. **USB 声卡误受 ES8388 `snd_ctl` 干扰**：[alsa_audio_device.cpp](../src/hal/alsa_audio_device.cpp) 原 `applyEs8388I2cFix()` 即使在 `enable_es8388_i2c_fix=false` 时也会对当前声卡执行 ES8388 混音器控制名写入，外接 USB 喇叭（`plughw:CARD=Device,DEV=0`）时存在副作用风险；
  3. **NexArm `0x33` 单舵机不自动锁止力矩 + 异步 `0x0B` 帧污染 RX FIFO**：实机对 `/dev/luma_nexarm` 下发 `moveSingleServo(1, ...)`（`0x33`）时，① 在舵机未锁止力矩态下 `0x33` 不会像 `0x08` 那样自动使能扭矩；② 抓包实证 ESP32 收到 `0x3D` / `0x33` 后会立即异步广播携带**运动前旧位置**的 `0x0B` 帧堆在内核串口缓冲中，导致随后 `NexArmDriver::getCurrentState()` 读走陈旧帧误判机械臂未移动。
- **工程根治与全闭环验收（2026-12-15）**：
  - **1) `udev` 拓扑绑定 + 抗噪协议栈 + `DoaYawMapper`**：落地 [99-luma-arm.rules](../deploy/udev/99-luma-arm.rules)（`/dev/luma_nexarm`/`/dev/luma_relay`/`/dev/luma_doa`/`/dev/luma_mic_acm`）；在 [linggou_doa_protocol.cpp](../src/perception/linggou_doa_protocol.cpp) 实现 `0xA5 0x01` 滑动同步 + 首载荷特征校验 + 补码校验 + 单字节防吞包回退 + 双层转义 JSON 解析 + 字符串阈值强校验；在 [doa_yaw_mapper.cpp](../src/algo/doa_yaw_mapper.cpp) 落地默认「临近钳位（`[-115°, +28°]`）+ 后向盲区拒止（`35°` 裕度）」策略并与 `SafetyGuard` 对齐（`+28° = 2366`）；
  - **2) USB 声卡隔离 + `ITransport::flushInput()` + `0x3D` 使能**：在 [alsa_audio_device.cpp](../src/hal/alsa_audio_device.cpp) 按 `snd_ctl_card_info` 识别仅对 `es8388` 执行板载混音器修复；为 [transport.hpp](../include/luma/hal/transport.hpp) / [posix_serial_transport.cpp](../src/hal/posix_serial_transport.cpp) 新增 `flushInput()`（`tcflush(TCIFLUSH)`）并在 [nexarm_driver.cpp](../src/execution/nexarm_driver.cpp) 同步查询前清空陈旧异步帧；在 [luma_doa_demo.cpp](../tools/luma_doa_demo.cpp) 与 [daemon_nodes.cpp](../src/app/daemon_nodes.cpp) 的 `--execute` `kLookAtYaw` 路径前置 `setTorque(true)`；
  - **3) 真机闭环验收**：已将 R1 唤醒词替换为 **`你好露玛`**（`threshold="700"`，重上电生效）；背景音乐下 `luma_doa_demo --mode self-test --dry-run` **`3/3`** 命中（`handshake_acks=1`, `angle_spread=4.0°`, `checksum_err=0`）；保守微动 `--execute --return-origin` 跑通 **`2/2` 闭环到位**（`ID1: 2042 -> 1949 (err=3)` / `-> 2103 (err=2)` -> 归位 `2042`）；`luma-audiod` + `luma-braind` + `luma-motiond` 真机 UDS 联调跑通 `doa_rx=1 -> voice_sent=1 -> motion_cmds=1`；WSL 三矩阵（ASan/TSan/Release）与 RK3588 原生 **`26/26`** 单测全绿。

### `ISS-018`｜全栈 DOA 标定与实机大角转向闭环：NexArm `0x33` 实际爬坡转速限制与 R1 KWS 偶发静默排查（🟢 已根治）
- **现象与实测根因**：
  1. **NexArm `0x33` 单舵机固件内部限速致大角 `0x0B` 读回误判**：实机对 `/dev/luma_nexarm` 下发大跨度 `kLookAtYaw`（如 `-45°` / `+36°`，请求时长 `700~1031ms`）后，固定等待 `dur_ms + 250ms` 立刻读回 `0x0B`，观测到 `ID1` 仅移动约 `100~160 pulses/s`（实际固件平滑转速约 **`10~15°/s`**），导致舵机仍在平稳运动途中即被误判为失配并提前触发重发或归位打断；
  2. **R1 阵列长时间频繁探测后偶发 KWS 静默**：连续高强度声学探测叠加打开 R1 UAC 录音口（`L6Microphone`）后，观测到 R1 控制串口仍可正常响应 `--query-version`，但不再吐出 `0x04` 唤醒帧；整机/R1 断电重上电后立即恢复（`self-test 2/2`，分值 `1358 / 1212`）。
- **工程根治与全栈真机验收（2026-12-15，Issue #14）**：
  - **1) 多方位圆周标定与配置持久化**：在 [doa_yaw_mapper.cpp](../src/algo/doa_yaw_mapper.cpp) 实现跨 `0°/360°` 圆周均值拟合与 `angle_sign ∈ {-1,+1}` 自动判别，固化 [doa_calibration.cfg](../config/doa_calibration.cfg)（结合桌面单应性定位的固定 USB 喇叭 `-11.0°` 与板载 ES8388 侧 `+90°` 共 12 组实采样本，拟合得 `zero_offset_deg=20.52, angle_sign=-1.0`，实测 USB 喇叭方向 `-12.5°~-15.5°`，偏差 `1.5°~4.5°`）；
  - **2) 进度感知 `0x0B` 到位轮询 + 低力矩护栏**：在 [luma_doa_demo.cpp](../tools/luma_doa_demo.cpp)、[luma_brain_demo.cpp](../tools/luma_brain_demo.cpp) 与 [daemon_nodes.cpp](../src/app/daemon_nodes.cpp) 统一接入进度感知 `0x0B` 轮询（检测到 `ID1` 误差持续收敛时以 `300ms` 步进等待平稳到位，仅在真正停滞/丢包时重试 `0x33`），并在 `luma-motiond` 与 `luma_brain_demo` 的 `kLookAtYaw` 前置 `R ≤ 250mm` 低力矩自动缩臂护栏与 `0x3D` 力矩使能；
  - **3) 先 `--dry-run` 后 `--execute` 全栈真机验收（含 `/dev/video83` 视觉核验）**：
    - `luma_doa_demo --execute --return-origin`：`1A` 真实标定配置转向 USB 喇叭（`raw=33.0° → -12.5°, ID1=1908, err=2`）、`1B` 左侧大角（`raw=33.0° → -45.0°, ID1=1540, err=4`, 1 次到位）、`1C` 靠墙钳位（`raw=41.0° → rel=+49.0° → clamped +28.0°/2366, ID1=2360, err=6`, 在 `+30°` 墙前平稳止步）及后向盲区零运动拒止（`raw=290.0° → kRejectedOutOfRange, moves_exec=0`）；
    - 单进程 `luma_brain_demo --execute`：自动加载 `doa_calibration.cfg` + USB 喇叭自唤醒“你好露玛” → `[DOA] raw=43.0° → -22.5°` → `[CMD] kLookAtYaw OK [EXEC]` → `kIdle → kOrienting → kObserving`（`look_at_ok=1, look_at_fail=0`, 稳态读回 `ID1=1794, yaw=-22.09°`）；
    - 四进程 `luma-audiod → luma-braind → luma-motiond --execute`：`doa_rx=1 → voice_sent=1 → motion_cmds=1 → [MOTIOND] kLookAtYaw OK deg=-35.48 target=1645 actual=1654 err=9 attempt=1 [EXEC]`（`look_at=1, retries=0, readback_ok=1, readback_fail=0`, 稳态 `ID1=1648, yaw=-35.18°`）；
    - WSL 三矩阵（ASan+UBSan / TSan / Release）与 RK3588 原生 **`26/26`** 单测全绿，0 警告。

### `ISS-019`｜双瓶（橙瓶+蓝瓶）桌面快照整理无人值守实机四联坑与全闭环验收（🟢 已根治）
- **现象与实测根因**：
  1. **蓝瓶漏检与键盘浅蓝键帽 HSV 重叠**：`yolov8.rknn` 在全局俯拍下对蓝瓶返回 `0` 检出；同时下方机械键盘浅蓝键帽 HSV（`H=98..103, S=53..85, V=126..201`）与蓝瓶（`H=96..101, S=44..101, V=144..182`）高度重叠，裸色阈值会被键盘劫持；
  2. **桌外木地板边缘穿透**：当机械臂偏向桌沿俯拍时，腕眼左侧木地板宽度达 `~42%` 穿透原 `bw < 0.35*cols` 过滤；全局画面顶部桌沿外木地板（`v < 0.24`）在橙瓶贴近桌沿时易与之连通；
  3. **旧单应性基座漂移与大半径高位 IK 顶限**：距 12-08 标定后实测 `Y` 轴存在约 `88mm` 偏移（通过腕眼无触碰悬停实拍提前发现并规避掉落风险）；且在 `R ≈ 376mm`（`X=361, Y=-107`）处抬至 `Z=220mm, Pitch=-68°` 触及 NexArm 逆解包络顶限（实测仅抬至 `152mm`），降至 `transit_z=205mm` 后全程零告警；
  4. **标签归位/互换死锁与 Wi-Fi 断链**：旧 `isInsideAnyDropZone()` 忽略标签，两瓶互换时无法识别错位且易发生目标槽位碰撞；长耗时测试期间 RK3588 USB Wi-Fi 仍会偶发休眠丢包。
- **工程根治与无人值守整机验收（2026-12-30）**：
  - **1) 共享 `DeskBottleDetector`**：抽离 [desk_bottle_detector.cpp](../src/perception/desk_bottle_detector.cpp)，全局端叠加 YOLO `person`/`keyboard` 掩码 + 顶部木地板屏蔽（`v < 0.24`），腕眼端按 `PickPlaceSkill::activeTargetLabel()` 严格锁色并放宽木地板宽度抑制（`bx <= 8 && bh > 0.42*rows`）；
  - **2) `PickPlaceSkill` 快照/默认布局与暂存位调度**：落地 `DeskLayoutSnapshot` 持久化（`saveDeskLayoutToFile`/`loadDeskLayoutFromFile`）、标签感知归位检查、`blockedByOtherFor()` 防自阻挡与 2-cycle `staging_slot` 解死锁，新增 `PP10`~`PP13` 单测并在 `luma_pick_demo` / `luma_brain_demo` / `luma-braind` / `luma-motiond` 补齐 `--layout` / `--mode snapshot|verify` / `kGripper` 闭环 `0x0B` 读回与退出低力矩安全停泊；
  - **3) 无人值守真机 5 阶段全闭环实证（配合 `COM8` 带外自动唤醒 + `nohup` 解耦）**：
    - 机械臂自主搬运橙瓶采样 4 点重标 `desk_homography.cfg`（`rms=0.00mm`），零运动捕获初始快照 `config/desk_snapshot.cfg`（橙瓶 `(307.6, -14.3)` 复检误差 `0.4mm`、蓝瓶 `(347.7, -106.6)` 误差 `0.8mm`）；
    - **Stage 2（自主摆乱双瓶）**：`tidied=2, retries=0, skipped=0`，Verify PASS（橙瓶误差 `7.3mm`、蓝瓶 `13.8mm`）；
    - **Stage 3（还原初始快照）**：`tidied=2, retries=0, skipped=0`，Verify PASS（橙瓶 `10.5mm`、蓝瓶 `17.3mm`）；
    - **Stage 4A（整理为默认模样）**：`tidied=2, retries=0, skipped=0`（期间 Wi-Fi 瞬断经 `COM8` 自动自愈不中断动作），Verify PASS（橙瓶 `7.8mm`、蓝瓶 `9.5mm`）；
    - **Stage 4B/4C（互换死锁防撞 + 预占跳过还原初始）**：验证 2-cycle 死锁自动借道暂存位（`staging=1`）并在落点距他槽 `36mm < 55mm` 时安全防撞中止；随后还原初始快照时准确跳过已归位蓝瓶、仅搬回橙瓶（`tidied=1`，Verify PASS，终态电压 `12.35V` 安全停泊）；
    - **Stage 5（四进程 UDS + 跨平台矩阵）**：RK3588 四进程 `--pick-layout` 联调 `routed=599, slow_kicked=0, tts_spoken=2`；WSL 三矩阵（ASan+UBSan / TSan / Release）与 RK3588 原生 **`26/26`** 单测全绿，0 警告；
    - **全流程实机录像验收（2026-12-30）**：针对桌面新增深蓝纸巾包干扰、橙瓶臂影亮度衰减及蓝瓶白标签锚点偏置，进一步收窄 `bottle_blue` HSV（`H=[90,110], S=[38,145]`）并叠加 YOLO `bottle/cup` 2.5× 语义加权、调整腕眼橙瓶阴影阈值（`s_min=68, v_min=112`）与 `workspace_y_max_mm=42.0`，最终完成 P0→P1(摆乱)→P2(恢复初始)→P3(默认模样)→P4(终态恢复初始) 全流程 **`0` 重试 PASS**，硬件 `mpph264enc` 编码归档至 `artifacts/videos/2026-12-30_101724_desk_tidy_acceptance_pass.mp4`（期间 `COM8` 带外看门狗自动自愈 4 次 Wi-Fi 瞬断，终态 `12.368 V` 安全停泊）。

### `ISS-020`｜抓取位姿精度、避碰轨迹规划与放置后二次检查/倾倒恢复机制缺失（🔴 未解决，GitHub Issue #21）
- **现象与算法短板**：
  1. **缺少放置后二次复检与倾倒恢复**：当前 `PickPlaceSkill` 在 `kRetracting` 后即标记槽位完成，未做放置后视觉直立/落点复检；也未利用 NexArm `0x0B` 夹爪闭环角度（实抓 `-7°~-13°` vs 滑脱 `-5°→+12°` vs 空抓 `+12°`）拦截空抓/滑脱；若瓶体在摆放中倾倒（高度约 `25mm < min_lamp_safe_z_mm=75mm`），无法识别倒伏态并触发恢复或安全降级；
  2. **抓取对准与转运避碰算法待升级**：当前依赖 2D HSV 质心 + 固定基坐标系 `offset_x=14mm` 开环偏置 + 单段 `0x08` 直线插补，易受阴影、白标签偏置影响，在密集布局或邻近桌面杂物/机械臂底座时缺少 2.5D 障碍物避碰与夹爪开合方向碰撞预检，且未随水平半径 `R` 动态求解逆解可达姿态。
- **后续演进跟踪**：已在 GitHub 建单跟踪（[Fruiticecake/luma-arm#21](https://github.com/Fruiticecake/luma-arm/issues/21)），按 `P0` 本体感知验抓 + `kVerifyingPlace` 二次复检 → `P1` 瓶盖/轮廓中心几何抓取 + 2.5D 绕障规划与倾倒分级恢复 → `P2` 逆解可达包络自适应分阶段实施。

### `ISS-021`｜V4 跨机真机联调双坑：时钟域错位致租约永不过期与冷开 UVC RPC 超时（🟢 已根治）
- **现象与实测根因**：
  1. **跨机时钟域错位（`spotlight_point` `ttl_ms` 租约失效）**：Windows 主机 `LumaBridgeClient` 发送 `issued_ms = Date.now()`（Unix 纪元 `~1.798e12 ms`），而板端 `EmbodiedToolRouter::handleSpotlightPoint` 原直接以 `req.issued_ms + ttl_ms` 计算到期时间并与 RK3588 单调开机时钟 `steadyNowMs()`（`~6.23e6 ms`）比较，导致真实 TCP 联调下 `ttl_ms=2500` 到期后灯头持续停留在 `(205, 19, 172, light=85%)` 不自动回位；
  2. **冷开 UVC `snap_camera` 实测耗时超出默认 RPC 超时**：按 `ISS-016` 每次抓拍后释放全局 UVC，叠加 3 帧预热与 `hw_mu_` 串行化后，`snap_camera('global')` 实测耗时 `2.3–5.6 s`，触发原默认 `rpcTimeoutMs=2000` 超时。
- **根治与真机闭环验收（2027-01-01，Swarm 联调 `#24`/`#26`）**：
  - 在 [tcp_json_bridge.cpp](../src/core/tcp_json_bridge.cpp) 对入站远端 `query` 强制盖章板端 `steadyNowMs()`，并在 [embodied_tool_router.cpp](../src/app/embodied_tool_router.cpp) 增加防御性边界保护（`issued_ms <= 0 || issued_ms >= 1e12` 回退 `steadyNowMs()`）及 `run_skill("home")` / `express_state("sleep_park")` 清除租约，补齐 [test_tcp_json_bridge.cpp](../tests/core/test_tcp_json_bridge.cpp) 回归用例；
  - 在 [verify-board.ts](../host/apps/luma-host/src/verify-board.ts) 将 `--rpc-timeout-ms` 默认设为 `12000` 且 `maxRetries: 0`（防止物理动作超时误重发），并将 `luma_v4_bridge --record-frames-dir` 文件名统一为 `frame_%06llu.jpg` 直接对接 `encode_verify_video.sh`；
  - **RK3588 真机实测 PASS**：ARM64（`RKNPU/ALSA/SHERPA_ONNX/ZENOH=ON`）`30/30` 单测全绿，Host `37/37` 全绿；Phase A `--dry-run`（`supply_mv=12354mV`, `snap_camera=2775ms`, `SafetyGuard` 拦截 `Z=20mm` 与 `yaw=40°`, UDP `:17448` `barge_in_flush=0.002ms`）；Phase B `--execute` 验证 `lamp_set`/`double_nod`/`spotlight_point(210,20,180,ttl_ms=2500)` **到期自动关灯回位**（`light_percent=0`, `X=132, Y=1, Z=172, supply_mv=12355mV`）；验收录像归档至 `artifacts/videos/2027-01-01_204013_v4_live_integration_pass.mp4`（H.264 `1280×720`, `10 fps`, `5.50 s`），黑匣子归档至 `artifacts/v4_dry_run.lumarec.zst` 与 `artifacts/v4_live_exec.lumarec.zst`。
- **待跟进备注**：① 静音室 `card 6 L6Microphone` 采样 `rms=0.02, peak=1`，待人声实测复核；② `sonora-ffi v0.3.0` 官方 Release 无 ARM64 预编译资产，暂保持 `LUMA_ENABLE_AEC3=OFF`；③ 2.4GHz USB Wi-Fi 长时间空闲仍会偶发休眠（建议舞台演示使用单根网线直连）。

### `ISS-022`｜V4 Step 1 聆构 R1 端云全双工音频桥接、USB 2.0 降级隔离与 `MOSS-Live` 线上控臂闭环五联坑（🟢 已根治，Issue #34）
- **现象与实测根因（5 重跨层耦合问题）**：
  1. **RK3588 USB 2.0 总线 `EHCI 480M → OHCI 12M` 降级与异常 UVC `5-1.4.2` 争用**：同一 USB 2.0 Hub 并发挂载 NexArm（`1Mbps` CH340）、LCUS-1 继电器（`9600bps`）、聆构 R1 六麦阵列（UAC `L6Microphone` + DOA 串口）与外置俯拍 UVC `5-1.4.2`（`/dev/video83`）时，异常 UVC 枚举与等时传输争用引发 USB 2.0 向 `OHCI 12Mbps` 退化，拖累 UAC 实时采音与串口帧稳定性；且原 `snap_camera` 按需冷开 UVC 耗时 `2.3–5.6s` 并与控臂共用阻塞路径；
  2. **聆构 R1 波束锁定陷阱与 UAC `~213` 帧分片 `-EAGAIN` 超时**：启动时若默认下发 `setBeam(0..5)` 会将 R1 锁死在单一窄波束而漏检其余方位唤醒（须保持 `init_beam = -1` 360° 全向搜寻，由唤醒事件自动锁定说话人方向波束）；同时 `hw:CARD=L6Microphone,DEV=0` 底层 UAC period（`~213` 帧）与 `20ms`（`320` 帧）不整除，单次 `readFrames()` 返回残片后报 `kTimeout (-EAGAIN)`，朴素补零会造成帧内波形撕裂，且待机态存在 `>50Hz` 全零包洪泛；
  3. **缺 ARM64 `sonora-ffi` 预编译库下的近场外放自打断（Self-Barge-In）**：在 `LUMA_ENABLE_AEC3=OFF` 下若走 `PassthroughAecEngine` 直传上行，外放播报的云端 TTS 声波耦合进 R1 麦克风后，会被 `MOSS-Live` 云端高敏 VAD 判为用户插话并下发 `response.audio.stop` 掐断自身播报；
  4. **`900ms` 串口 `0x0B` 闭环读回阻塞 `20ms` 音频线程与防跌落急停边界**：DOA 唤醒转向（`look_at_speaker`）或离线急停（`"停下来"`）若在音频/RPC 线程直接同步等待 `900–1100ms` 运动与 `0x0B` 读回，会瞬间饿死 `20ms` ALSA 采放环触发 `XRUN`；且急停绝不能高空切断无刹车舵机力矩（`ISS-015` 悬臂跌落风险）或残留未过期的 `spotlight_point` 租约；
  5. **`api.moss.cn` 生产网关协议契约差异与跨机播放回执失步**：线上 `moss-live-1.1` 网关：① 要求 `session.update` 显式携带 `wake_policy: { type: 'speech' }` 且 `idle_timeout_s <= 60`（传 `180` 会被线上网关以 `invalid session configuration` 拒绝）；② 音频轮次以 `response.done`（而非仅 `response.audio.done`）收尾，漏处理会导致 `PlaybackAckController` 卡死不发 `playback.completed`；③ 提交 `function_call_output` 后必须等待 `conversation.item.created` 确认再发 `response.create({ response: { call_ids: [callId] } })` 才能继续工具链播报；④ 生产网关拒绝 `conversation.item.create` 注入 `type: 'message'` 文本（`ORCH` 待审通知须改走在线 `session.update` 动态合并系统指令）；⑤ 下行 `24kHz` PCM16 需抗混叠重采样为板端 `:17448` `16kHz` LUAU 帧，且 `playback.chunk.completed` 必须按真实 `20ms` 播完时刻回执，否则打断截断时长严重失真。
- **工程根治方案**：
  - **板端 C++17（[aec_engine.hpp](../include/luma/perception/aec_engine.hpp)、[aec_engine.cpp](../src/perception/aec_engine.cpp)、[embodied_tool_router.cpp](../src/app/embodied_tool_router.cpp)、[luma_v4_bridge.cpp](../tools/luma_v4_bridge.cpp)）**：
    - **MIPI 视觉旁路隔离 USB Hub**：隔离坏 UVC `5-1.4.2`，全局相机切至零 USB Hub 负载的 MIPI CSI `/dev/video62`（GStreamer NV12 `1280×720` 独立 `cam_thread_` 常驻刷帧 + `5 FPS` 轻量 JPEG 录帧），使全局 `snap_camera` 脱离 `hw_mu_` 降至 `<2ms` 内存编码，腕眼抓拍继续遵循 `DualCameraMux`；
    - **零依赖 `EchoGuardAecEngine` + 双路采集扇出**：基于无锁 SPSC `FarEndReferenceRing` 与 `2 × 10ms` 子帧契约实现 `320ms` 滑动参考包络 + `280ms` 混响尾音保持 + 在线声学耦合估计 + `2.2×` 双讲破门 / DOA 唤醒 `1.0s` 强开窗；R1 默认 `init_beam = -1` 360° 全向搜寻，补齐 UAC 短步进拼帧、待机零包节流与连续 8 次超时句柄自愈；`16kHz` 采集双路扇出至离线 `SherpaKwsEngine`（自适应防削顶增益 + `"停下来"` 多声调断网急停 + `ISS-018` 唤醒兜底）与 UDP `:17448` 上行，下行 `barge_in_flush` `<20ms` 清空 `AdaptiveJitterBuffer`、`ALSA drop()` 并重置回声尾音；
    - **快慢硬隔离 `AsyncActionWorker` + 防跌落急停**：引入有界抢占式 `AsyncActionWorker` 将 `900ms` `0x0B` 串口动作彻底移出 `20ms` ALSA 线程；`emergencyStopLocked` 立即关灯并平滑归位低力矩安全位姿（不断力矩防跌落），同步调用 `EmbodiedToolRouter::cancelSpotlightLease()` 清除聚光灯租约。
  - **主机 TypeScript（[pcm-resampler.ts](../host/packages/voice-hub/src/pcm-resampler.ts)、[udp-audio-endpoint.ts](../host/apps/luma-host/src/udp-audio-endpoint.ts)、[moss-live-provider.ts](../host/packages/voice-hub/src/moss-live-provider.ts)、[stage-console](../host/apps/stage-console/src/server.ts)、[verify-live-voice.ts](../host/apps/luma-host/src/verify-live-voice.ts)）**：
    - 落地零原生依赖盒式抗混叠重采样 `downsamplePcm16Mono`（`24kHz → 16kHz`）与 `UdpAudioBridgeEndpoint`（首包空静音头注册对端 + `2s` 保活、`stage-ptt` 门控 `160ms`/8 帧唤醒前导环、漂移补偿 `20ms` 下行节拍器在尾片真实发出时触发 `markNextChunkPlayed()` 回执、`<20ms` `clear()` 触发 UDP `barge_in_flush`）；
    - 全量对齐 `MossLiveVoiceProvider` 生产协议、`stage-console` WebSocket 双向 `set_audio_mode` / 空格键 `PTT`，并在 `verify-live-voice.ts` 提供 `--stim-mode demo` 确定性端云控臂闭环验收（跳过外放空气耦合，将板端 VITS 语料重采样为 `16kHz` `640B/20ms` 帧直喂上行，保留 `:17448` 真实下行播报、R1 采集统计与板端物理执行闭环）。
- **跨平台单测与 RK3588 真机 Stage A / Stage B 闭环验收（2027-01-02）**：
  - **测试矩阵全绿（0 警告）**：WSL 三矩阵 `ctest`（`build-release` `30/30` `7.11s`、`build-asan` `30/30` `18.12s`、`build-tsan` `30/30` `7.81s`）与 RK3588 原生 `aarch64` `ctest`（`30/30` `6.95s`）全绿；Host TypeScript `typecheck` `0` 错误、`lint` `0` 警告、`vitest` `11/11` 文件 **`39/39`** 用例全绿（`3.32s`）；
  - **Stage A（`--dry-run` 真实云端联调，`artifacts/v4_step1_dry_run.json`）**：`verify:board` 通过（MIPI `/dev/video62` `snap_camera` `69ms`、`SafetyGuard` 拦截 `Z=20mm` 与 `yaw=40°`、UDP `:17448` `barge_in_flush=0.033ms`、`aec_backend="echo-guard"`）；`verify:live-voice --stim-mode demo` 直连 `wss://api.moss.cn/v1/realtime?model=moss-live-1.1`（`moss-live-1.1-2026-12-03`，`handshakeMs=1454.7ms`），`voiceErrors=[]`，`latestArmSupplyMv=12356mV`，完整跑通 `query_desk_memory` → `spotlight_point(215, -14, 180, light_pct=85, ttl_ms=8000)` + 8s 到期归位 → `orch_dispatch(tsk_yMTE3aF)` → `in_progress(lamp_breathe)` → `review(double_nod)` → `orch_review_action(approve)` → `done` → `express_state(lamp_set, light_pct=0)`（UDP `uplinkPacketsReceived=4474`, `downlinkSlicesSent=1852`, `chunksAcked=378`）；
  - **Stage B（`--execute` 真机物理控臂闭环 + 安全停泊 + H.264 录像归档，`artifacts/v4_step1_live_exec.json`）**：直连 `api.moss.cn`（`handshakeMs=1153ms`），`voiceErrors=[]`，`latestArmSupplyMv=12355mV`（初始 `12357mV >= 10500mV`），`snap_camera` `86ms`（`103008` B64 chars），物理执行 `query_desk_memory` → `spotlight_point(215, -14, 180, light_pct=85, ttl_ms=8000)` 及 8s 租约自动回位 → `orch_dispatch(tsk_fhq8BAg)` → `in_progress(lamp_breathe)` → `review(double_nod)` → `orch_review_action(approve -> done)` → `express_state(lamp_set, light_pct=0)`（UDP `uplinkPacketsReceived=4908`, `downlinkSlicesSent=2044`, `chunksAcked=416`，扬声器播报期间 `EchoGuard` 压制 `max_clean_rms=0` 防自激）；`SIGINT` 触发 `[TEARDOWN] Smoothly parking arm to low-torque pose (94.00, 1.00, 123.00)` 且 `light_percent=0` 安全停泊后，经 `mpph264enc` 独立编码归档至 `artifacts/videos/2027-01-02_225332_v4_cloud_to_arm_e2e_pass.mp4`（`26.42 MiB / 27,704,079 B`，H.264 `1280×720`，`5 FPS`，`515` 帧，`103.00s`），同步归档 `v4_step1_dry_run.lumarec.zst` 与 `v4_step1_live_exec.lumarec.zst`。
- **上游 PR 评估**：`闭源不可提 / 平台与硬件特例`（`MOSS-Live` 服务端网关与聆构 R1 DSP 固件均闭源；`sonora-ffi v0.3.0` 缺 ARM64 预编译包属上游发版产物缺失，已通过自研零依赖 `EchoGuardAecEngine` 闭环规避；RK3588 USB 2.0 Hub 降级属外设拓扑带宽特例）。
