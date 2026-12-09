"""Room memory: remembers the static objects the car has seen, recognises them again, guesses the room.

Without odometry the car does not know *where* it is, so objects are remembered by class + appearance
(hue/saturation histogram of the box), not by position. Two identical-looking chairs therefore merge into one entry.

- An object is "novel" until it has been inspected: seen closer than INSPECT_M, or seen for a long time
  (SEEN_LONG sightings, for things the car can't get close to, like a TV on a wall). Novel objects attract the car.
- People and animals are never stored (they move).
- Persisted in brain/memory/room.json plus a thumbnail per object in brain/memory/thumbs/.
"""
import json
import threading
import time
from pathlib import Path

import cv2
import numpy as np

MOVING = {"person", "bird", "cat", "dog", "horse", "sheep", "cow", "elephant", "bear", "zebra", "giraffe"}
MIN_CONF = 0.5
MATCH = 0.70          # histogram correlation needed to call it the same object
INSPECT_M = 1.2       # seen this close = inspected
SEEN_LONG = 40        # ... or seen this many times (at most 2 per second)
MIN_SIGHTINGS = 3     # don't chase one-frame false positives

ROOMS = {
    "living room": {"couch": 3, "tv": 3, "potted plant": 1, "remote": 2, "vase": 1, "clock": 0.5, "book": 0.5},
    "kitchen": {"refrigerator": 3, "oven": 3, "microwave": 3, "toaster": 3, "sink": 1.5, "bowl": 1, "cup": 0.5,
                "bottle": 0.5, "knife": 1, "spoon": 1, "fork": 1},
    "bedroom": {"bed": 4, "teddy bear": 1, "clock": 0.5, "book": 0.5},
    "office / study": {"laptop": 2, "keyboard": 2, "mouse": 2, "book": 1, "chair": 0.5, "cell phone": 0.5,
                       "tv": 0.5, "scissors": 0.5},
    "dining room": {"dining table": 3, "chair": 1, "wine glass": 1, "cup": 0.5, "bowl": 0.5},
    "bathroom": {"toilet": 4, "sink": 1.5, "toothbrush": 2, "hair drier": 2},
}


def signature(img: np.ndarray, box) -> np.ndarray | None:
    H, W = img.shape[:2]
    x1, y1, x2, y2 = (int(box[0] * W), int(box[1] * H), int(box[2] * W), int(box[3] * H))
    if x2 - x1 < 8 or y2 - y1 < 8:
        return None
    hsv = cv2.cvtColor(img[y1:y2, x1:x2], cv2.COLOR_BGR2HSV)
    hist = cv2.calcHist([hsv], [0, 1], None, [16, 8], [0, 180, 0, 256])
    cv2.normalize(hist, hist)
    return hist.flatten().astype(np.float32)


class RoomMemory:
    def __init__(self, root: Path, names: list[str]):
        self.root = root
        self.thumbs = root / "thumbs"
        self.thumbs.mkdir(parents=True, exist_ok=True)
        self.file = root / "room.json"
        self.names = names
        self.items: list[dict] = []
        self.next_id = 1
        self.version = 0
        self.dirty = False
        self.last_save = 0.0
        self.lock = threading.Lock()
        self._load()

    # ---- persistence
    def _load(self):
        if not self.file.exists():
            return
        data = json.loads(self.file.read_text())
        self.next_id = data.get("next_id", 1)
        for it in data.get("items", []):
            it["sig"] = np.array(it["sig"], np.float32)
            self.items.append(it)

    def save(self, force: bool = False):
        with self.lock:
            if not self.dirty or (not force and time.time() - self.last_save < 10):
                return
            data = {"next_id": self.next_id,
                    "items": [{**it, "sig": it["sig"].round(5).tolist()} for it in self.items]}
            self.dirty = False
            self.last_save = time.time()
        tmp = self.file.with_suffix(".tmp")
        tmp.write_text(json.dumps(data))
        tmp.replace(self.file)

    def forget(self):
        with self.lock:
            self.items = []
            self.next_id = 1
            self.version += 1
            self.dirty = True
            for f in self.thumbs.glob("*.jpg"):
                f.unlink()
        self.save(force=True)

    # ---- observation
    def observe(self, img: np.ndarray, dets, dists=None) -> list[bool]:
        """dets: (cls, conf, x1, y1, x2, y2) normalised. Returns a novel flag per detection."""
        now = time.time()
        flags = []
        with self.lock:
            for i, (cls, conf, *box) in enumerate(dets):
                name = self.names[cls] if cls < len(self.names) else str(cls)
                if name in MOVING or conf < MIN_CONF:
                    flags.append(False)
                    continue
                sig = signature(img, box)
                if sig is None:
                    flags.append(False)
                    continue
                dist = dists[i] if dists else 0.0
                item, best = None, MATCH
                for it in self.items:
                    if it["cls"] != cls:
                        continue
                    score = cv2.compareHist(it["sig"], sig, cv2.HISTCMP_CORREL)
                    if score >= best:
                        item, best = it, score
                if item is None:
                    item = {"id": self.next_id, "cls": int(cls), "name": name, "sig": sig, "count": 0,
                            "first": now, "last": 0.0, "inspected": False, "min_dist": 0.0, "best_area": 0.0}
                    self.next_id += 1
                    self.items.append(item)
                    self.version += 1
                if now - item["last"] >= 0.5:
                    item["count"] += 1
                    item["last"] = now
                    item["sig"] = item["sig"] * 0.9 + sig * 0.1
                    self.dirty = True
                if dist > 0:
                    item["min_dist"] = dist if item["min_dist"] == 0 else min(item["min_dist"], dist)
                if not item["inspected"] and ((0 < dist < INSPECT_M) or item["count"] >= SEEN_LONG):
                    item["inspected"] = True
                    self.version += 1
                area = (box[2] - box[0]) * (box[3] - box[1])
                if area > item["best_area"] * 1.2:
                    self._thumb(img, box, item["id"])
                    item["best_area"] = area
                    self.version += 1
                flags.append(not item["inspected"] and item["count"] >= MIN_SIGHTINGS)
        self.save()
        return flags

    def _thumb(self, img, box, item_id):
        H, W = img.shape[:2]
        x1, y1, x2, y2 = (int(box[0] * W), int(box[1] * H), int(box[2] * W), int(box[3] * H))
        crop = img[y1:y2, x1:x2]
        s = 128 / max(crop.shape[:2])
        if s < 1:
            crop = cv2.resize(crop, (max(1, int(crop.shape[1] * s)), max(1, int(crop.shape[0] * s))))
        cv2.imwrite(str(self.thumbs / f"{item_id}.jpg"), crop, [cv2.IMWRITE_JPEG_QUALITY, 85])

    # ---- interpretation
    def summary(self) -> dict:
        with self.lock:
            items = [{k: v for k, v in it.items() if k not in ("sig", "best_area")} for it in self.items
                     if it["count"] >= MIN_SIGHTINGS]
        counts: dict[str, int] = {}
        for it in items:
            counts[it["name"]] = counts.get(it["name"], 0) + 1
        scores = {room: sum(w * min(counts.get(c, 0), 3) for c, w in cues.items()) for room, cues in ROOMS.items()}
        room, score = max(scores.items(), key=lambda kv: kv[1])
        total = sum(scores.values())
        if score < 2:
            guess = "not sure yet — keep exploring"
        else:
            clues = [c for c in ROOMS[room] if counts.get(c)]
            guess = f"looks like a {room} ({', '.join(clues[:4])})"
            if total and score / total < 0.5:
                guess += ", or a mixed space"
        items.sort(key=lambda it: -it["last"])
        return {"room": guess, "scores": {k: round(v, 1) for k, v in scores.items() if v},
                "counts": counts, "items": items, "version": self.version}
