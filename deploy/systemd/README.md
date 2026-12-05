# Luma Arm V2 四进程 `systemd` 部署说明

## 1. 进程拓扑与故障域隔离

| Unit | 进程 | 核心职责 | 保活与看门狗策略 |
|---|---|---|---|
| `luma-motiond.service` | `luma-motiond` | UDS Hub + NexArm + LCUS-1 + L3 `SafetyGuard` + 500ms 分级看门狗 | `OOMScoreAdjust=-500`，`RestartSec=0.5` |
| `luma-visiond.service` | `luma-visiond` | 双摄采集 + RKNPU + `ShmFramePool` 写者 | 崩溃后新写者 `shm_unlink` 重建新 inode；`motiond` 停伺服不断灯 |
| `luma-audiod.service` | `luma-audiod` | `sherpa-onnx` KWS + `AsyncTtsSpeaker`（`flock` 保护共享 `i2c-7`） | 崩溃仅静默降级，不打断控臂与台灯 |
| `luma-braind.service` | `luma-braind` | `SkillRegistry` + `AgentHarness` + SHM 只读读者 | 崩溃触发 `motiond` 停臂熄灯并锁存，重启发显式恢复指令解栓 |

## 2. 安装与启停（RK3588）

```bash
sudo cp build/luma-motiond build/luma-visiond build/luma-audiod build/luma-braind /usr/local/bin/
sudo cp deploy/systemd/luma*.service deploy/systemd/luma.target /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now luma.target
```

## 3. 现场 `kill -9` 演练与日志观测

```bash
# 查看四进程状态
systemctl status luma-motiond luma-visiond luma-audiod luma-braind

# 模拟脑进程崩溃并实时观察看门狗熔断与重启恢复
sudo kill -9 $(pgrep -x luma-braind)
journalctl -u luma-motiond -u luma-braind -f
```
