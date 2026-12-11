# V3 Cross-Machine Transport Bridge (`ITransportBridge` & Optional Zenoh)

## 1. Architecture Boundary

`luma-arm` strictly separates intra-board real-time control from cross-machine observability & remote Agent RPC:

- **On-board real-time path (unchanged)**: `UdsMessageBus` + `ShmFramePool` (`luma-motiond`, `luma-visiond`, `luma-braind`, `luma-audiod`) with zero-copy POSIX SHM and deterministic sub-10ms E-stop watchdog.
- **Cross-machine bridge (`luma::core::ITransportBridge`)**:
  - Decoupled interface in `include/luma/core/transport_bridge.hpp` with a zero-dependency loopback implementation (`InProcTransportBridge`) for default builds and offline unit/TSan testing.
  - Optional CMake flag `-DLUMA_ENABLE_ZENOH=ON` enables linking against `zenoh-c` / `zenoh-cpp` when cross-machine telemetry or remote Agent `Queryable` is deployed on a LAN host.

## 2. Key Expression Schema

| Pattern | Direction | QoS | Purpose |
| :--- | :--- | :--- | :--- |
| `luma/v3/telemetry/arm_state` | Board -> Host | `kDropTelemetry` | Periodic 6D pose, servo pulses, lamp PWM, safety latch |
| `luma/v3/telemetry/scene` | Board -> Host | `kDropTelemetry` | High-level scene summary (no raw RGB/NV12 frames over Wi-Fi) |
| `luma/v3/agent/tool/**` | Host -> Board | `kBlockRealtime` | Remote Agent `Queryable` tool calls (`set_lamp`, `move_pose`, `pick_place`) |

## 3. Safety & Idempotency Invariants

Remote Agent RPCs **never** bypass local safety:

1. **Epoch ABA Guard**: Every `ToolQueryRequest` carries a monotonic `epoch`. If `req.epoch < active_epoch`, the bridge immediately rejects with `ErrorCode::kCancelled` before invoking any handler.
2. **Bounded `cmd_seq` Idempotency Cache**: Retried RPCs with the same `(epoch, cmd_seq)` return the cached `ToolQueryResponse` (`deduplicated = true`) without re-triggering physical arm motion.
3. **Injected `SafetyValidatorFn`**: Upper layers (`app` / `motiond`) bind `luma::safety::SafetyGuard` into `ITransportBridge::setSafetyValidator(...)`, preserving the strict acyclic DAG (`core` never depends on `safety`).

## 4. Linux `RLIMIT_MEMLOCK` Pitfall (`mlock(-ENOMEM)`)

On Ubuntu/Debian and RK3588 embedded Linux images, the default per-process `RLIMIT_MEMLOCK` is often `64 KB` (`ulimit -l`). Enabling Zenoh shared-memory transport or pinning real-time pages under `64 KB` causes `mlock()` to fail with `-ENOMEM` (verified in `exp-094`).

Before launching a `LUMA_ENABLE_ZENOH=ON` bridge daemon with SHM/pinned buffers:

- **Interactive shell**:
  ```bash
  ulimit -l unlimited   # or at least 65536 (64 MB)
  ```
- **systemd service unit**:
  ```ini
  [Service]
  LimitMEMLOCK=infinity
  ```
- Or disable Zenoh SHM in the session JSON config when operating purely over TCP/UDP LAN links.
