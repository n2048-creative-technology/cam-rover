"""YOLO (v8/11 ONNX export, output [1, 4+classes, N]) on ONNX Runtime CPU."""
import ast
import os
from dataclasses import dataclass

import cv2
import numpy as np
import onnxruntime as ort

from .coco import COCO_NAMES


@dataclass
class Detection:
    cls: int
    conf: float
    x1: float   # normalised 0..1
    y1: float
    x2: float
    y2: float

    def as_tuple(self):
        return (self.cls, self.conf, self.x1, self.y1, self.x2, self.y2)


class Detector:
    def __init__(self, model_path: str, conf: float = 0.35, iou: float = 0.45, threads: int | None = None):
        so = ort.SessionOptions()
        so.intra_op_num_threads = threads or max(1, (os.cpu_count() or 4) // 2)
        self.session = ort.InferenceSession(model_path, so, providers=["CPUExecutionProvider"])
        inp = self.session.get_inputs()[0]
        self.input_name = inp.name
        h, w = inp.shape[2], inp.shape[3]
        self.size = (int(h) if isinstance(h, int) else 320, int(w) if isinstance(w, int) else 320)
        self.conf, self.iou = conf, iou
        meta = self.session.get_modelmeta().custom_metadata_map
        try:
            names = ast.literal_eval(meta["names"])
            self.names = [names[i] for i in range(len(names))]
        except (KeyError, ValueError, SyntaxError):
            self.names = COCO_NAMES

    def __call__(self, bgr: np.ndarray) -> list[Detection]:
        H, W = bgr.shape[:2]
        sh, sw = self.size
        r = min(sh / H, sw / W)
        nh, nw = round(H * r), round(W * r)
        dy, dx = (sh - nh) // 2, (sw - nw) // 2
        canvas = np.full((sh, sw, 3), 114, np.uint8)
        canvas[dy:dy + nh, dx:dx + nw] = cv2.resize(bgr, (nw, nh), interpolation=cv2.INTER_LINEAR)
        blob = np.ascontiguousarray(canvas[:, :, ::-1].transpose(2, 0, 1)[None], dtype=np.float32) / 255.0
        out = self.session.run(None, {self.input_name: blob})[0][0].T    # (N, 4 + classes)
        scores = out[:, 4:]
        cls = scores.argmax(1)
        conf = scores[np.arange(len(cls)), cls]
        keep = conf >= self.conf
        if not keep.any():
            return []
        boxes, cls, conf = out[keep, :4], cls[keep], conf[keep]
        x1 = (boxes[:, 0] - boxes[:, 2] / 2 - dx) / r
        y1 = (boxes[:, 1] - boxes[:, 3] / 2 - dy) / r
        bw, bh = boxes[:, 2] / r, boxes[:, 3] / r
        rects = np.stack([x1, y1, bw, bh], 1)
        idx = cv2.dnn.NMSBoxesBatched(rects.tolist(), conf.tolist(), cls.tolist(), self.conf, self.iou)
        dets = []
        for i in np.array(idx).flatten():
            x, y, w, h = rects[i]
            dets.append(Detection(int(cls[i]), float(conf[i]),
                                  float(np.clip(x / W, 0, 1)), float(np.clip(y / H, 0, 1)),
                                  float(np.clip((x + w) / W, 0, 1)), float(np.clip((y + h) / H, 0, 1))))
        dets.sort(key=lambda d: -d.y2)   # closest first
        return dets
