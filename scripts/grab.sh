#!/bin/bash
# Grab one frame from the OV9281 and render it to a grayscale JPEG/PNG.
#
# Usage: scripts/grab.sh [output.jpg] [exposure_us] [gain]
#   output     default: shot.jpg
#   exposure   default: 8000  (microseconds)
#   gain       default: 48    (16 = 1x, 256 = ~16x)
#
# Requires: v4l2-utils, python3 + numpy + opencv (cv2).
set -e

OUT="${1:-shot.jpg}"
EXP="${2:-8000}"
GAIN="${3:-48}"
DEV="${DEV:-/dev/video0}"
RAW="$(mktemp /tmp/ov9281_raw.XXXX.bin)"
trap 'rm -f "$RAW"' EXIT

v4l2-ctl -d "$DEV" --set-ctrl=exposure="$EXP" --set-ctrl=gain="$GAIN" 2>/dev/null || true
v4l2-ctl -d "$DEV" \
    --set-fmt-video=width=1280,height=800,pixelformat=RG10 \
    --stream-mmap=3 --stream-count=1 --stream-to="$RAW"

python3 - "$RAW" "$OUT" <<'PY'
import numpy as np, cv2, sys
raw = np.frombuffer(open(sys.argv[1], 'rb').read(), dtype=np.uint16).reshape(800, 1280)
# Drop the first few NVCSI sync rows; OV9281 is monochrome -> take the high 10 bits.
img = np.clip(raw[4:].astype(np.float32) / 64.0, 0, 1023)
lo, hi = np.percentile(img, [0.5, 99.5])
norm = np.clip((img - lo) / max(hi - lo, 1), 0, 1)
out = (norm ** (1 / 2.2) * 255).astype(np.uint8)   # linear sensor -> display gamma
cv2.imwrite(sys.argv[2], out, [cv2.IMWRITE_JPEG_QUALITY, 95])
print(f"{sys.argv[2]}: 10-bit min={img.min():.0f} max={img.max():.0f} mean={img.mean():.0f}")
PY
