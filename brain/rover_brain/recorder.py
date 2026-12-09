"""Saves frames + perception + the car's decision for building datasets later (datasets/<session>/)."""
import json
import time
from pathlib import Path


class Recorder:
    def __init__(self, root: Path):
        self.root = root
        self.dir: Path | None = None
        self.index = None
        self.count = 0

    @property
    def active(self) -> bool:
        return self.dir is not None

    def start(self):
        if self.active:
            return
        self.dir = self.root / time.strftime("%Y%m%d-%H%M%S")
        (self.dir / "frames").mkdir(parents=True, exist_ok=True)
        self.index = open(self.dir / "index.jsonl", "a", encoding="utf-8")
        self.count = 0

    def stop(self):
        if self.index:
            self.index.close()
        self.dir, self.index = None, None

    def write(self, frame, perception: dict, telemetry: dict | None):
        if not self.active:
            return
        name = f"{frame.frame_id:08d}.jpg"
        (self.dir / "frames" / name).write_bytes(frame.jpeg)
        tel = telemetry or {}
        row = {"frame": name, "car_ms": frame.car_ms, "wall": time.time(), "perc": perception,
               "mode": tel.get("mode"), "steer": tel.get("steer"), "throttle": tel.get("throttle"),
               "reason": tel.get("reason")}
        self.index.write(json.dumps(row) + "\n")
        self.count += 1
