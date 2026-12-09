"""Depth Anything V2 (metric, indoor, small) on ONNX Runtime CPU: per-pixel distance in metres.

Model: depth-anything/Depth-Anything-V2-Metric-Indoor-Small-hf, exported by tools/export_depth.sh.
On an i7-3632QM: ~0.4 s at 252x196 input, ~0.65 s at 336x252. Runs in its own thread at whatever rate it manages;
the newest depth map is attached to every perception message.
"""
import os

import cv2
import numpy as np
import onnxruntime as ort

MEAN = np.array([0.485, 0.456, 0.406], np.float32)
STD = np.array([0.229, 0.224, 0.225], np.float32)

# Band of rows used for per-column obstacle distance. The floor just in front of the car fills the bottom rows and
# is always close, so we look higher up, where anything standing on the floor rises into view.
BAND_TOP, BAND_BOTTOM = 0.30, 0.72


class DepthEstimator:
    def __init__(self, model_path: str, size: tuple[int, int] = (196, 252), threads: int | None = None):
        so = ort.SessionOptions()
        so.intra_op_num_threads = threads or max(1, (os.cpu_count() or 4) // 4)
        self.session = ort.InferenceSession(model_path, so, providers=["CPUExecutionProvider"])
        self.input_name = self.session.get_inputs()[0].name
        h, w = size
        self.size = (h - h % 14, w - w % 14)   # ViT patch size

    def __call__(self, bgr: np.ndarray) -> np.ndarray:
        """Returns depth in metres, same aspect as the input (the model's fixed output resolution)."""
        h, w = self.size
        x = cv2.resize(bgr, (w, h), interpolation=cv2.INTER_AREA)[:, :, ::-1].astype(np.float32) / 255.0
        x = ((x - MEAN) / STD).transpose(2, 0, 1)[None]
        return self.session.run(None, {self.input_name: np.ascontiguousarray(x)})[0][0]


def column_distances(depth: np.ndarray) -> tuple[float, float, float]:
    """Nearest distance (10th percentile, metres) in the left / centre / right third of the obstacle band."""
    H = depth.shape[0]
    band = depth[int(H * BAND_TOP):int(H * BAND_BOTTOM)]
    return tuple(float(np.percentile(c, 10)) for c in np.array_split(band, 3, axis=1))


def sector_distances(depth: np.ndarray, n: int = 9) -> list[float]:
    """Nearest distance (10th percentile, metres) in n vertical sectors of the obstacle band, left to right."""
    H = depth.shape[0]
    band = depth[int(H * BAND_TOP):int(H * BAND_BOTTOM)]
    return [float(np.percentile(c, 10)) for c in np.array_split(band, n, axis=1)]


def box_distance(depth: np.ndarray, x1: float, y1: float, x2: float, y2: float) -> float:
    """Distance to a detected object (normalised box): 25th percentile of the box's central region."""
    H, W = depth.shape
    cx1, cx2 = x1 + (x2 - x1) * 0.25, x2 - (x2 - x1) * 0.25
    cy1, cy2 = y1 + (y2 - y1) * 0.15, y2 - (y2 - y1) * 0.15
    r = depth[int(cy1 * H):max(int(cy2 * H), int(cy1 * H) + 1), int(cx1 * W):max(int(cx2 * W), int(cx1 * W) + 1)]
    return float(np.percentile(r, 25)) if r.size else 0.0


def colorize(depth: np.ndarray, max_m: float = 6.0, quality: int = 70) -> bytes:
    """JPEG of the depth map: red/yellow = near, blue = far (TURBO colormap)."""
    v = np.clip(255.0 - depth / max_m * 255.0, 0, 255).astype(np.uint8)
    return cv2.imencode(".jpg", cv2.applyColorMap(v, cv2.COLORMAP_TURBO), [cv2.IMWRITE_JPEG_QUALITY, quality])[1].tobytes()
