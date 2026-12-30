# `luma-arm` 仓库协作与真机验证约定

## 1. 真机验证全程录像归档规则（强制）

每次执行真机硬件验证、整机联调或功能验收时，**必须全程录制验收录像并归档到固定路径**：

- **上位机固定保存目录**：`D:\software\MyProject\luma-arm\artifacts\videos\`（已纳入 `.gitignore`，不提交进 Git 仓库）
- **命名规范**：`YYYY-MM-DD_HHMMSS_<scenario>_<pass|fail>.mp4`（例如 `2026-12-30_174500_desk_tidy_full_acceptance_pass.mp4`）
- **录制与编码要求**：
  1. 控臂主进程运行期间仅执行低开销帧落盘（如 `luma_pick_demo --record-frames-dir /tmp/luma_rec --record-label "..."`），严禁在机械臂悬空期间于主控进程内执行阻塞式软件 MP4 编码（防阻塞心跳/控臂周期）；
  2. 待全部测试完成且机械臂安全停泊至低力矩位后，再调用 `scripts/encode_verify_video.sh <frames_dir> <output.mp4> [fps]` 在板端独立编码为标准 H.264 `.mp4`（优先 RK3588 硬件 `mpph264enc`，自动回退 `x264enc`）并拉回上位机固定目录；
  3. 交付验收结论时，必须提供可点击的录像文件路径、视频时长/分辨率确认以及各阶段客观指标。

## 2. 物理安全与 RK3588 防断链规范

- 任何真机动作必须经 `SafetyGuard` 校验，默认零运动（`inspect` / `--dry-run`），显式 `--execute` 解锁；测试结束与异常退出必须先平稳停泊回低力矩位。
- 远程操控 RK3588 需防范 USB Wi-Fi 休眠断链（`ISS-007`）：板端长任务使用 `nohup timeout` 与 SSH 解耦，SSH 配置短超时，必要时通过有线串口 `COM8` 自动唤醒（严禁发送含 `fiq` 字样文本）。
