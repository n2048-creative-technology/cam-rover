#!/usr/bin/env bash
# Exports Ultralytics YOLO11n (COCO, 80 classes) to ONNX into brain/models/ (default 320 px).
# Uses a separate throw-away venv (torch CPU) so the brain itself only needs onnxruntime.
# Note: Ultralytics models/weights are AGPL-3.0.
set -euo pipefail
cd "$(dirname "$0")/.."
SIZE=320
[ $# -gt 0 ] && SIZE=$1
VENV=.venv-export
[ -d "$VENV" ] || uv venv "$VENV" --python 3.12
uv pip install --python "$VENV" torch torchvision --index-url https://download.pytorch.org/whl/cpu
uv pip install --python "$VENV" ultralytics onnx onnxslim
mkdir -p models
cd models
"../$VENV/bin/python" - "$SIZE" <<'EOF'
import sys, shutil
from ultralytics import YOLO
size = int(sys.argv[1])
path = YOLO("yolo11n.pt").export(format="onnx", imgsz=size, opset=12, simplify=True, dynamic=False)
shutil.move(path, f"yolo11n-{size}.onnx")
print("wrote", f"yolo11n-{size}.onnx")
EOF
