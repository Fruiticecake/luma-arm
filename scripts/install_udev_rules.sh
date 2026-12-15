#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RULE_SRC="${SCRIPT_DIR}/../deploy/udev/99-luma-arm.rules"
RULE_DST="/etc/udev/rules.d/99-luma-arm.rules"

if [[ ! -f "${RULE_SRC}" ]]; then
    echo "[FAIL] Missing udev rules source: ${RULE_SRC}" >&2
    exit 1
fi

install -m 0644 "${RULE_SRC}" "${RULE_DST}"
udevadm control --reload-rules
udevadm trigger --subsystem-match=tty
sleep 1

echo "[OK] Installed ${RULE_DST}. Current /dev/luma_* symlinks:"
ls -la /dev/luma_* 2>/dev/null || echo "[WARN] No /dev/luma_* symlinks found yet (check USB connections/devpath)."
