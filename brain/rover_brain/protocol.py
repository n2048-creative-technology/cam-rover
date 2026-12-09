"""Wire format shared with the firmware. See docs/PROTOCOL.md."""
import struct
from dataclasses import dataclass

FRAME_HEADER = struct.Struct("<2sBBIIHH")   # magic "RF", version, flags, frame id, car ms, width, height
FRAME_MAGIC = b"RF"
DEPTH_MAGIC = b"RD"   # same header, payload = colourised depth JPEG (dashboard only)


@dataclass
class Frame:
    frame_id: int
    car_ms: int
    width: int
    height: int
    jpeg: bytes
    raw: bytes   # header + jpeg, relayed to browsers unchanged


def parse_frame(data: bytes) -> Frame | None:
    if len(data) < FRAME_HEADER.size:
        return None
    magic, _ver, _flags, fid, ms, w, h = FRAME_HEADER.unpack_from(data)
    if magic != FRAME_MAGIC:
        return None
    return Frame(fid, ms, w, h, data[FRAME_HEADER.size:], data)


def pack_frame(frame_id: int, car_ms: int, width: int, height: int, jpeg: bytes, magic: bytes = FRAME_MAGIC) -> bytes:
    return FRAME_HEADER.pack(magic, 1, 0, frame_id, car_ms & 0xFFFFFFFF, width, height) + jpeg


def perception_message(frame: Frame, dets, free, dists=None, dist=None, depth_age_ms=None, sectors=None,
                       novel=None) -> dict:
    """dets: (cls, conf, x1, y1, x2, y2) normalised 0..1; free: (l, c, r) 0..1.
    dists: per-detection distance in metres; dist: (l, c, r) and sectors: 9 nearest-obstacle distances in metres;
    novel: per-detection flag from the room memory.
    Each detection row: [cls, conf %, x1, y1, x2, y2 (0..1000), dist cm (0 = unknown), novel 0/1]."""
    rows = []
    for i, (c, p, *box) in enumerate(dets[:24]):
        rows.append([int(c), int(round(p * 100)), *(int(round(v * 1000)) for v in box),
                     int(round(dists[i] * 100)) if dists else 0, int(bool(novel and novel[i]))])
    msg = {"t": "perc", "f": frame.frame_id, "ts": frame.car_ms, "d": rows,
           "free": [int(round(v * 1000)) for v in free]}
    if dist is not None:
        msg["dist"] = [int(round(v * 100)) for v in dist]   # cm
        msg["dage"] = int(depth_age_ms or 0)
    if sectors is not None:
        msg["sec"] = [int(round(v * 100)) for v in sectors]   # cm, left to right
    return msg
