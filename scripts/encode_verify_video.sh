#!/usr/bin/env bash
set -euo pipefail

if [ $# -lt 2 ]; then
    echo "Usage: $0 <frames_dir> <output.mp4> [fps]" >&2
    exit 2
fi

FRAMES_DIR="$1"
OUT_MP4="$2"
FPS="${3:-12}"

COUNT=$(find "$FRAMES_DIR" -maxdepth 1 -name 'frame_*.jpg' | wc -l)
if [ "$COUNT" -lt 1 ]; then
    echo "[ENCODE-ERR] No frame_*.jpg found in $FRAMES_DIR" >&2
    exit 1
fi

mkdir -p "$(dirname "$OUT_MP4")"
rm -f "$OUT_MP4"

echo "[ENCODE] Encoding $COUNT frames from $FRAMES_DIR at ${FPS} fps -> $OUT_MP4"

# Prefer RK3588 hardware MPP H.264 encoder; fall back to x264enc if unavailable.
if gst-inspect-1.0 mpph264enc >/dev/null 2>&1; then
    if gst-launch-1.0 -e \
        multifilesrc location="${FRAMES_DIR}/frame_%06d.jpg" start-index=1 \
            caps="image/jpeg,framerate=${FPS}/1" \
        ! jpegdec ! videoconvert ! video/x-raw,format=NV12 \
        ! mpph264enc bps=2500000 gop=24 \
        ! h264parse ! mp4mux faststart=true \
        ! filesink location="$OUT_MP4" >/dev/null 2>&1 && [ -s "$OUT_MP4" ]; then
        echo "[ENCODE] OK (mpph264enc): $(ls -lh "$OUT_MP4")"
        exit 0
    fi
    echo "[ENCODE-WARN] mpph264enc failed, falling back to x264enc..." >&2
    rm -f "$OUT_MP4"
fi

gst-launch-1.0 -e \
    multifilesrc location="${FRAMES_DIR}/frame_%06d.jpg" start-index=1 \
        caps="image/jpeg,framerate=${FPS}/1" \
    ! jpegdec ! videoconvert ! video/x-raw,format=I420 \
    ! x264enc speed-preset=veryfast bitrate=2200 key-int-max=24 \
    ! h264parse ! mp4mux faststart=true \
    ! filesink location="$OUT_MP4" >/dev/null 2>&1

if [ ! -s "$OUT_MP4" ]; then
    echo "[ENCODE-ERR] Output MP4 is empty: $OUT_MP4" >&2
    exit 1
fi

echo "[ENCODE] OK (x264enc): $(ls -lh "$OUT_MP4")"
