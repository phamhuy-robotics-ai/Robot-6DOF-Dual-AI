#!/usr/bin/env bash
set -e
cd "$(dirname "$0")"
export OMP_NUM_THREADS=3
exec ~/robot_ai/wrist_seg_v2/.venv/bin/python3 pi_web_app.py \
  --engine cpp \
  --port /dev/ttyAMA0 \
  --speed 3 \
  --http-port 8080 "$@"
