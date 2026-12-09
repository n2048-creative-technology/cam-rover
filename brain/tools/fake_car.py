"""Pretend to be the car: stream a webcam / video / image to the brain and print what comes back.

  uv run python tools/fake_car.py --source 0            # laptop webcam
  uv run python tools/fake_car.py --source clip.mp4 --seconds 20
"""
import argparse
import asyncio
import json
import sys
import time
from pathlib import Path

import cv2
import websockets

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rover_brain.protocol import pack_frame  # noqa: E402


async def run(args):
    src = int(args.source) if args.source.isdigit() else args.source
    still = None
    cap = None
    if isinstance(src, str) and src.lower().endswith((".jpg", ".jpeg", ".png")):
        still = cv2.imread(src)
    else:
        cap = cv2.VideoCapture(src)
    t0 = time.monotonic()
    ms = lambda: int((time.monotonic() - t0) * 1000)  # noqa: E731
    lat, percs, fid = [], 0, 0
    async with websockets.connect(args.url, max_size=1 << 21) as ws:
        await ws.send(json.dumps({"t": "hello", "fw": "fake_car", "camera": str(args.source)}))

        async def reader():
            nonlocal percs
            async for m in ws:
                if isinstance(m, str):
                    msg = json.loads(m)
                    if msg.get("t") == "perc":
                        percs += 1
                        lat.append(ms() - msg["ts"])
                        if percs % 10 == 1:
                            print(f"perc frame {msg['f']}: {len(msg['d'])} dets {msg['d'][:3]} free {msg['free']} "
                                  f"infer {msg.get('ms')} ms loop {lat[-1]} ms", flush=True)
                    elif msg.get("t") in ("mode", "drive", "cam", "carout"):
                        print("command from dashboard:", msg, flush=True)

        rtask = asyncio.create_task(reader())
        while time.monotonic() - t0 < args.seconds:
            if still is not None:
                img = still
            else:
                ok, img = cap.read()
                if not ok:
                    if isinstance(src, str):
                        cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                        continue
                    break
            img = cv2.resize(img, (320, 240))
            jpeg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()
            fid += 1
            await ws.send(pack_frame(fid, ms(), 320, 240, jpeg))
            if fid % 3 == 0:
                await ws.send(json.dumps({"t": "tel", "up": ms(), "rssi": -50, "mode": "stop", "steer": 0,
                                          "throttle": 0, "reason": "fake car", "tx_fps": args.fps}))
            await asyncio.sleep(1 / args.fps)
        rtask.cancel()
    if lat:
        lat.sort()
        print(f"sent {fid} frames, got {percs} perceptions, loop latency median {lat[len(lat)//2]} ms, "
              f"p90 {lat[int(len(lat)*0.9)]} ms")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", default="ws://127.0.0.1:8765/ws/car")
    ap.add_argument("--source", default="0")
    ap.add_argument("--fps", type=float, default=15)
    ap.add_argument("--seconds", type=float, default=1e9)
    asyncio.run(run(ap.parse_args()))
