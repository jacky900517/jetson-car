#!/usr/bin/env bash
set -euo pipefail
PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
exec python3 "$PROJECT_DIR/lane-benchmark/server.py" \
  --host 0.0.0.0 --port 8083 \
  --video-dir "$PROJECT_DIR/.runtime/lane-benchmark/videos" \
  --engine "$PROJECT_DIR/.runtime/lane-benchmark/models/yolo26n-lane-v1/best.fp16.engine" \
  "$@"
