#!/usr/bin/env bash
# V2 Four-Process Daemon Soak & Fault-Injection Harness (Refs #2)
# Launches luma-motiond, luma-visiond, luma-braind, and luma-audiod, samples
# /proc/<pid>/status VmRSS/VmHWM into a CSV log, and optionally injects
# SIGKILL crashes on luma-visiond and luma-braind to verify recovery.

set -euo pipefail

BUILD_DIR="build"
DURATION_SEC=1800
SAMPLE_INTERVAL_SEC=10
INJECT_FAULTS=0
MOCK_MODE=0
OUT_CSV=""

usage() {
    cat <<'EOF'
Usage: scripts/v2_daemon_soak.sh [options]
  --build-dir <dir>            Build directory containing luma-*d binaries (default: build)
  --duration-sec <sec>         Total soak duration in seconds (default: 1800)
  --sample-interval-sec <sec>  /proc VmRSS/VmHWM sampling period (default: 10)
  --inject-faults              Inject kill -9 on luma-visiond and luma-braind mid-run & respawn
  --mock                       Run daemons with --mock (for offline/WSL dry-runs)
  --out-csv <path>             Output CSV path (default: /tmp/luma_soak_<ts>.csv)
  -h, --help                   Show this help
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --build-dir) BUILD_DIR="$2"; shift 2 ;;
        --duration-sec) DURATION_SEC="$2"; shift 2 ;;
        --sample-interval-sec) SAMPLE_INTERVAL_SEC="$2"; shift 2 ;;
        --inject-faults) INJECT_FAULTS=1; shift ;;
        --mock) MOCK_MODE=1; shift ;;
        --out-csv) OUT_CSV="$2"; shift 2 ;;
        -h|--help) usage; exit 0 ;;
        *) echo "Unknown argument: $1" >&2; usage >&2; exit 2 ;;
    esac
done

MOTIOND="${BUILD_DIR}/luma-motiond"
VISIOND="${BUILD_DIR}/luma-visiond"
BRAIND="${BUILD_DIR}/luma-braind"
AUDIOD="${BUILD_DIR}/luma-audiod"

for bin in "$MOTIOND" "$VISIOND" "$BRAIND" "$AUDIOD"; do
    if [[ ! -x "$bin" ]]; then
        echo "[ERROR] Missing executable: $bin" >&2
        exit 1
    fi
done

RUN_TAG="soak_$$_$(date +%s)"
SOCK="/tmp/luma_${RUN_TAG}.sock"
GSHM="/luma_g_${RUN_TAG}"
WSHM="/luma_w_${RUN_TAG}"
LOG_DIR="/tmp/luma_${RUN_TAG}_logs"
mkdir -p "$LOG_DIR"

if [[ -z "$OUT_CSV" ]]; then
    OUT_CSV="/tmp/luma_${RUN_TAG}.csv"
fi

MOCK_FLAGS=()
if [[ "$MOCK_MODE" -eq 1 ]]; then
    MOCK_FLAGS+=(--mock)
fi

PID_MOTIOND=""
PID_VISIOND=""
PID_BRAIND=""
PID_AUDIOD=""

stop_pid() {
    local pid="$1"
    if [[ -n "$pid" ]] && kill -0 "$pid" 2>/dev/null; then
        kill -TERM "$pid" 2>/dev/null || true
        for _ in $(seq 1 20); do
            if ! kill -0 "$pid" 2>/dev/null; then
                break
            fi
            sleep 0.1
        done
        kill -KILL "$pid" 2>/dev/null || true
        wait "$pid" 2>/dev/null || true
    fi
}

cleanup() {
    stop_pid "$PID_BRAIND"
    stop_pid "$PID_AUDIOD"
    stop_pid "$PID_VISIOND"
    stop_pid "$PID_MOTIOND"
    rm -f "$SOCK" "/dev/shm${GSHM}" "/dev/shm${WSHM}"
}
trap cleanup EXIT INT TERM

read_proc_kb() {
    local pid="$1"
    local field="$2"
    if [[ -r "/proc/${pid}/status" ]]; then
        awk -v key="${field}:" '$1 == key { print $2; found=1; exit } END { if (!found) print 0 }' "/proc/${pid}/status"
    else
        echo 0
    fi
}

start_visiond() {
    "$VISIOND" --socket "$SOCK" --global-shm "$GSHM" --wrist-shm "$WSHM" \
        --fps 20 --hb-ms 60 --scenario reading "${MOCK_FLAGS[@]}" \
        >"${LOG_DIR}/visiond.log" 2>&1 &
    PID_VISIOND=$!
}

start_braind() {
    "$BRAIND" --socket "$SOCK" --global-shm "$GSHM" --wrist-shm "$WSHM" \
        --hb-ms 60 --tick-ms 20 --debounce-ms 80 --observe-ms 80 \
        --book-lost-ms 15000 --lux 10 "${MOCK_FLAGS[@]}" \
        >"${LOG_DIR}/braind.log" 2>&1 &
    PID_BRAIND=$!
}

start_audiod() {
    "$AUDIOD" --socket "$SOCK" --hb-ms 60 --inject-wake-ms 100 "${MOCK_FLAGS[@]}" \
        >"${LOG_DIR}/audiod.log" 2>&1 &
    PID_AUDIOD=$!
}

echo "[SOAK] Starting luma-motiond on ${SOCK}..."
"$MOTIOND" --socket "$SOCK" --watchdog-ms 400 --arm-state-ms 40 "${MOCK_FLAGS[@]}" \
    >"${LOG_DIR}/motiond.log" 2>&1 &
PID_MOTIOND=$!

for _ in $(seq 1 50); do
    if [[ -S "$SOCK" ]]; then
        break
    fi
    sleep 0.1
done
if [[ ! -S "$SOCK" ]]; then
    echo "[ERROR] luma-motiond socket did not appear at ${SOCK}" >&2
    exit 1
fi

start_visiond
start_braind
start_audiod

echo "elapsed_s,daemon,pid,vm_rss_kb,vm_hwm_kb,alive" >"$OUT_CSV"
echo "[SOAK] Running for ${DURATION_SEC}s (sample=${SAMPLE_INTERVAL_SEC}s, inject_faults=${INJECT_FAULTS}, mock=${MOCK_MODE})"
echo "[SOAK] CSV metrics -> ${OUT_CSV}"

START_TS=$(date +%s)
VISION_FAULT_DONE=0
BRAIN_FAULT_DONE=0
VISION_FAULT_AT=$(( DURATION_SEC / 3 ))
BRAIN_FAULT_AT=$(( (DURATION_SEC * 2) / 3 ))
if [[ "$VISION_FAULT_AT" -lt 1 ]]; then VISION_FAULT_AT=1; fi
if [[ "$BRAIN_FAULT_AT" -le "$VISION_FAULT_AT" ]]; then BRAIN_FAULT_AT=$(( VISION_FAULT_AT + 1 )); fi

while true; do
    NOW_TS=$(date +%s)
    ELAPSED=$(( NOW_TS - START_TS ))

    for pair in "motiond:${PID_MOTIOND}" "visiond:${PID_VISIOND}" "braind:${PID_BRAIND}" "audiod:${PID_AUDIOD}"; do
        name="${pair%%:*}"
        pid="${pair##*:}"
        if kill -0 "$pid" 2>/dev/null; then
            rss=$(read_proc_kb "$pid" "VmRSS")
            hwm=$(read_proc_kb "$pid" "VmHWM")
            echo "${ELAPSED},${name},${pid},${rss},${hwm},1" >>"$OUT_CSV"
        else
            echo "${ELAPSED},${name},${pid},0,0,0" >>"$OUT_CSV"
            echo "[ERROR] Daemon ${name} (pid=${pid}) exited unexpectedly at t=${ELAPSED}s!" >&2
            exit 1
        fi
    done

    if [[ "$INJECT_FAULTS" -eq 1 && "$VISION_FAULT_DONE" -eq 0 && "$ELAPSED" -ge "$VISION_FAULT_AT" ]]; then
        echo "[SOAK] t=${ELAPSED}s Injecting SIGKILL into luma-visiond (pid=${PID_VISIOND})"
        kill -KILL "$PID_VISIOND" 2>/dev/null || true
        wait "$PID_VISIOND" 2>/dev/null || true
        sleep 0.5
        start_visiond
        echo "[SOAK] Respawned luma-visiond (pid=${PID_VISIOND})"
        VISION_FAULT_DONE=1
    fi

    if [[ "$INJECT_FAULTS" -eq 1 && "$BRAIN_FAULT_DONE" -eq 0 && "$ELAPSED" -ge "$BRAIN_FAULT_AT" ]]; then
        echo "[SOAK] t=${ELAPSED}s Injecting SIGKILL into luma-braind (pid=${PID_BRAIND})"
        kill -KILL "$PID_BRAIND" 2>/dev/null || true
        wait "$PID_BRAIND" 2>/dev/null || true
        sleep 0.5
        start_braind
        echo "[SOAK] Respawned luma-braind (pid=${PID_BRAIND})"
        BRAIN_FAULT_DONE=1
    fi

    if [[ "$ELAPSED" -ge "$DURATION_SEC" ]]; then
        break
    fi

    REMAIN=$(( DURATION_SEC - ELAPSED ))
    SLEEP_FOR="$SAMPLE_INTERVAL_SEC"
    if [[ "$REMAIN" -lt "$SLEEP_FOR" ]]; then
        SLEEP_FOR="$REMAIN"
    fi
    sleep "$SLEEP_FOR"
done

echo "[SOAK] Completed ${DURATION_SEC}s run cleanly. Peak VmRSS / VmHWM summary:"
awk -F, 'NR > 1 {
    if ($4 > max_rss[$2]) max_rss[$2] = $4;
    if ($5 > max_hwm[$2]) max_hwm[$2] = $5;
} END {
    for (d in max_rss) {
        printf("  %-8s peak_VmRSS=%d KB  peak_VmHWM=%d KB\n", d, max_rss[d], max_hwm[d]);
    }
}' "$OUT_CSV" | sort
