#!/usr/bin/env bash
# Exports Depth-Anything-V2-Metric-Indoor-Small (output: metres) to ONNX into brain/models/.
# Input height/width are dynamic (multiples of 14). Reuses the throw-away export venv from export_model.sh.
set -euo pipefail
cd "$(dirname "$0")/.."
VENV=.venv-export
[ -d "$VENV" ] || uv venv "$VENV" --python 3.12
uv pip install --python "$VENV" torch --index-url https://download.pytorch.org/whl/cpu
uv pip install --python "$VENV" transformers onnx onnxscript onnxslim
mkdir -p models
"$VENV/bin/python" - <<'EOF'
import torch
from transformers import AutoModelForDepthEstimation

REPO = "depth-anything/Depth-Anything-V2-Metric-Indoor-Small-hf"
OUT = "models/depth-anything-v2-metric-indoor-small.onnx"
model = AutoModelForDepthEstimation.from_pretrained(REPO).eval()

class Wrap(torch.nn.Module):
    def __init__(self, m):
        super().__init__()
        self.m = m
    def forward(self, pixel_values):
        return self.m(pixel_values=pixel_values).predicted_depth   # (1, H, W) metres

dummy = torch.randn(1, 3, 252, 336)
kw = dict(input_names=["pixel_values"], output_names=["depth"], opset_version=17,
          dynamic_axes={"pixel_values": {2: "h", 3: "w"}, "depth": {1: "h", 2: "w"}})
try:
    torch.onnx.export(Wrap(model), dummy, OUT, dynamo=False, **kw)
except TypeError:
    torch.onnx.export(Wrap(model), dummy, OUT, **kw)
import onnxslim, onnx
onnx.save(onnxslim.slim(onnx.load(OUT)), OUT)
print("wrote", OUT)
EOF
