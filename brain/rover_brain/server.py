"""cam-rover brain: receives the car's camera + telemetry, runs perception, serves the dashboard.

Run:  uv run python -m rover_brain   (from brain/)
"""
import argparse
import asyncio
import json
import logging
import threading
import time
from contextlib import asynccontextmanager
from pathlib import Path

import cv2
import numpy as np
import uvicorn
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.staticfiles import StaticFiles

from . import freespace
from .coco import COCO_NAMES
from .protocol import Frame, parse_frame, perception_message
from .recorder import Recorder

log = logging.getLogger("brain")
ROOT = Path(__file__).resolve().parents[2]
FORWARD_TO_CAR = {"mode", "drive", "cam", "carout"}


class Client:
    """A browser. Frames go through a tiny queue that drops the oldest, so a slow tab never stalls the car."""

    def __init__(self, ws: WebSocket):
        self.ws = ws
        self.queue: asyncio.Queue = asyncio.Queue(maxsize=3)
        self.task: asyncio.Task | None = None

    def push(self, item):
        if self.queue.full():
            try:
                self.queue.get_nowait()
            except asyncio.QueueEmpty:
                pass
        self.queue.put_nowait(item)

    async def pump(self):
        while True:
            item = await self.queue.get()
            if isinstance(item, bytes):
                await self.ws.send_bytes(item)
            else:
                await self.ws.send_text(item)


class Hub:
    def __init__(self, detector, names):
        self.detector = detector
        self.names = names
        self.car: WebSocket | None = None
        self.car_hello: dict | None = None
        self.telemetry: dict | None = None
        self.clients: set[Client] = set()
        self.loop: asyncio.AbstractEventLoop | None = None
        self.latest: Frame | None = None
        self.new_frame = threading.Event()
        self.stop = threading.Event()
        self.infer_ms = 0.0
        self.infer_count = 0
        self.rx_count = 0
        self.rates = {"infer_fps": 0.0, "rx_fps": 0.0}
        self.recorder = Recorder(ROOT / "datasets")

    def broadcast(self, item):
        for c in list(self.clients):
            c.push(item)

    async def send_car(self, msg: dict):
        if self.car is not None:
            try:
                await self.car.send_text(json.dumps(msg, separators=(",", ":")))
            except Exception:   # noqa: BLE001 - car went away mid-send
                pass

    def status(self) -> dict:
        return {"t": "brain", "car": self.car is not None, "uis": len(self.clients),
                "infer_ms": round(self.infer_ms, 1), "detector": self.detector is not None,
                "recording": self.recorder.active, "rec_frames": self.recorder.count, **self.rates}

    # perception worker (thread): always works on the newest frame, drops the rest
    def worker(self):
        while not self.stop.is_set():
            if not self.new_frame.wait(0.5):
                continue
            self.new_frame.clear()
            frame = self.latest
            if frame is None:
                continue
            img = cv2.imdecode(np.frombuffer(frame.jpeg, np.uint8), cv2.IMREAD_COLOR)
            if img is None:
                continue
            t0 = time.perf_counter()
            dets = [d.as_tuple() for d in self.detector(img)] if self.detector else []
            free = freespace.estimate(img, dets)
            dt = (time.perf_counter() - t0) * 1000
            self.infer_ms = dt if self.infer_ms == 0 else self.infer_ms * 0.8 + dt * 0.2
            self.infer_count += 1
            msg = perception_message(frame, dets, free)
            msg["ms"] = round(dt, 1)
            if self.loop:
                asyncio.run_coroutine_threadsafe(self.on_perception(msg, frame), self.loop)

    async def on_perception(self, msg: dict, frame: Frame):
        await self.send_car(msg)
        self.broadcast(json.dumps(msg, separators=(",", ":")))
        self.recorder.write(frame, msg, self.telemetry)

    async def ticker(self):
        last = time.monotonic()
        while True:
            await asyncio.sleep(1.0)
            now = time.monotonic()
            dt = now - last
            last = now
            self.rates = {"infer_fps": round(self.infer_count / dt, 1), "rx_fps": round(self.rx_count / dt, 1)}
            self.infer_count = self.rx_count = 0
            self.broadcast(json.dumps(self.status()))


def build_app(hub: Hub) -> FastAPI:
    @asynccontextmanager
    async def lifespan(_app):
        hub.loop = asyncio.get_running_loop()
        threading.Thread(target=hub.worker, daemon=True, name="perception").start()
        tick = asyncio.create_task(hub.ticker())
        yield
        hub.stop.set()
        tick.cancel()
        hub.recorder.stop()

    app = FastAPI(lifespan=lifespan)

    @app.websocket("/ws/car")
    async def car_ws(ws: WebSocket):
        await ws.accept()
        if hub.car is not None:
            log.warning("new car connection replaces the old one")
            try:
                await hub.car.close()
            except Exception:   # noqa: BLE001
                pass
        hub.car = ws
        log.info("car connected from %s", ws.client.host if ws.client else "?")
        hub.broadcast(json.dumps(hub.status()))
        try:
            while True:
                m = await ws.receive()
                if m["type"] == "websocket.disconnect":
                    break
                if m.get("bytes"):
                    frame = parse_frame(m["bytes"])
                    if frame:
                        hub.latest = frame
                        hub.rx_count += 1
                        hub.new_frame.set()
                        hub.broadcast(frame.raw)
                elif m.get("text"):
                    try:
                        msg = json.loads(m["text"])
                    except json.JSONDecodeError:
                        continue
                    if msg.get("t") == "tel":
                        hub.telemetry = msg
                    elif msg.get("t") == "hello":
                        hub.car_hello = msg
                        log.info("car hello: %s", msg)
                    hub.broadcast(m["text"])
        except WebSocketDisconnect:
            pass
        finally:
            if hub.car is ws:
                hub.car = None
                log.info("car disconnected")
                hub.broadcast(json.dumps(hub.status()))

    @app.websocket("/ws/ui")
    async def ui_ws(ws: WebSocket):
        await ws.accept()
        client = Client(ws)
        hub.clients.add(client)
        client.task = asyncio.create_task(client.pump())
        await ws.send_text(json.dumps({"t": "hello", "names": hub.names, "car": hub.car_hello}))
        await ws.send_text(json.dumps(hub.status()))
        if hub.telemetry:
            await ws.send_text(json.dumps(hub.telemetry))
        try:
            while True:
                msg = json.loads(await ws.receive_text())
                t = msg.get("t")
                if t in FORWARD_TO_CAR:
                    await hub.send_car(msg)
                elif t == "record":
                    if msg.get("on"):
                        hub.recorder.start()
                    else:
                        hub.recorder.stop()
                    hub.broadcast(json.dumps(hub.status()))
        except (WebSocketDisconnect, json.JSONDecodeError, RuntimeError):
            pass
        finally:
            hub.clients.discard(client)
            client.task.cancel()

    app.mount("/", StaticFiles(directory=ROOT / "dashboard", html=True), name="dashboard")
    return app


def main():
    ap = argparse.ArgumentParser(description="cam-rover brain")
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--model", default=str(ROOT / "brain" / "models" / "yolo11n-320.onnx"))
    ap.add_argument("--conf", type=float, default=0.35)
    ap.add_argument("--threads", type=int, default=None)
    ap.add_argument("--no-detector", action="store_true", help="free-space only")
    args = ap.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s")

    detector, names = None, COCO_NAMES
    if not args.no_detector:
        if Path(args.model).exists():
            from .detector import Detector
            detector = Detector(args.model, conf=args.conf, threads=args.threads)
            names = detector.names
            log.info("detector %s, input %s, %d classes", args.model, detector.size, len(names))
        else:
            log.warning("model %s not found: running free-space only (see brain/README.md)", args.model)
    hub = Hub(detector, names)
    uvicorn.run(build_app(hub), host=args.host, port=args.port, log_level="warning", ws_max_size=1 << 21)


if __name__ == "__main__":
    main()
