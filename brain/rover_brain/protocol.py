"""Wire format shared with the firmware. See docs/PROTOCOL.md."""
import struct
from dataclasses import dataclass

FRAME_HEADER = struct.Struct("<2sBBIIHH")   # magic "RF", version, flags, frame id, car ms, width, height
FRAME_MAGIC = b"RF"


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


def pack_frame(frame_id: int, car_ms: int, width: int, height: int, jpeg: bytes) -> bytes:
    return FRAME_HEADER.pack(FRAME_MAGIC, 1, 0, frame_id, car_ms & 0xFFFFFFFF, width, height) + jpeg


def perception_message(frame: Frame, dets, free) -> dict:
    """dets: list of (cls, conf, x1, y1, x2, y2) with coords normalised 0..1; free: (l, c, r) 0..1."""
    return {
        "t": "perc",
        "f": frame.frame_id,
        "ts": frame.car_ms,
        "d": [[int(c), int(round(p * 100)), *(int(round(v * 1000)) for v in box)] for c, p, *box in dets[:24]],
        "free": [int(round(v * 1000)) for v in free],
    }
