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

from . import depth, freespace
from .memory import RoomMemory
from .coco import COCO_NAMES
from .protocol import DEPTH_MAGIC, Frame, pack_frame, parse_frame, perception_message
from .recorder import Recorder

log = logging.getLogger("brain")
ROOT = Path(__file__).resolve().parents[2]
FORWARD_TO_CAR = {"mode", "drive", "cam", "carout"}
DEPTH_MAX_AGE_S = 1.0   # older depth is not attached to perception


class Client:
    """A browser. Camera and depth frames each have a latest-only slot (a slow tab skips frames instead of
    stalling the car); text messages (perception, telemetry) queue separately so they are not crowded out."""

    def __init__(self, ws: WebSocket):
        self.ws = ws
        self.frame: bytes | None = None
        self.depth: bytes | None = None
        self.texts: asyncio.Queue = asyncio.Queue(maxsize=64)
        self.wake = asyncio.Event()
        self.task: asyncio.Task | None = None

    def push(self, item):
        if isinstance(item, bytes):
            if item[:2] == DEPTH_MAGIC:
                self.depth = item
            else:
                self.frame = item
        else:
            if self.texts.full():
                self.texts.get_nowait()
            self.texts.put_nowait(item)
        self.wake.set()

    async def pump(self):
        while True:
            await self.wake.wait()
            self.wake.clear()
            while not self.texts.empty():
                await self.ws.send_text(self.texts.get_nowait())
            if self.depth is not None:
                data, self.depth = self.depth, None
                await self.ws.send_bytes(data)
            if self.frame is not None:
                data, self.frame = self.frame, None
                await self.ws.send_bytes(data)


class Hub:
    def __init__(self, detector, names, depth=None, memory: RoomMemory | None = None):
        self.detector = detector
        self.memory = memory
        self.memory_version_sent = -1
        self.depth = depth
        self.depth_map = None          # (map, monotonic time, frame) of the newest depth result
        self.depth_event = threading.Event()
        self.depth_ms = 0.0
        self.depth_count = 0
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
        self.rates = {"infer_fps": 0.0, "rx_fps": 0.0, "depth_fps": 0.0}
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
                "depth": self.depth is not None, "depth_ms": round(self.depth_ms, 1),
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
            dists = dist = age = sectors = None
            dm = self.depth_map
            if dm is not None and time.monotonic() - dm[1] < DEPTH_MAX_AGE_S:
                dmap = dm[0]
                dists = [depth.box_distance(dmap, *d[2:]) for d in dets]
                dist = depth.column_distances(dmap)
                sectors = depth.sector_distances(dmap, 9)
                age = (time.monotonic() - dm[1]) * 1000
            novel = self.memory.observe(img, dets, dists) if self.memory else None
            msg = perception_message(frame, dets, free, dists, dist, age, sectors, novel)
            msg["ms"] = round(dt, 1)
            if self.loop:
                asyncio.run_coroutine_threadsafe(self.on_perception(msg, frame), self.loop)

    # depth worker (thread): slower than detection, also always on the newest frame
    def depth_worker(self):
        while not self.stop.is_set():
            if not self.depth_event.wait(0.5):
                continue
            self.depth_event.clear()
            frame = self.latest
            if frame is None:
                continue
            img = cv2.imdecode(np.frombuffer(frame.jpeg, np.uint8), cv2.IMREAD_COLOR)
            if img is None:
                continue
            t0 = time.perf_counter()
            dmap = self.depth(img)
            dt = (time.perf_counter() - t0) * 1000
            self.depth_ms = dt if self.depth_ms == 0 else self.depth_ms * 0.8 + dt * 0.2
            self.depth_count += 1
            self.depth_map = (dmap, time.monotonic(), frame)
            if self.clients:
                jpeg = depth.colorize(dmap)
                h, w = dmap.shape
                data = pack_frame(frame.frame_id, frame.car_ms, w, h, jpeg, DEPTH_MAGIC)
                if self.loop:
                    self.loop.call_soon_threadsafe(self.broadcast, data)   # asyncio queues are not thread-safe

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
            self.rates = {"infer_fps": round(self.infer_count / dt, 1), "rx_fps": round(self.rx_count / dt, 1),
                          "depth_fps": round(self.depth_count / dt, 1)}
            self.infer_count = self.rx_count = self.depth_count = 0
            self.broadcast(json.dumps(self.status()))
            if self.memory and self.memory.version != self.memory_version_sent:
                self.memory_version_sent = self.memory.version
                self.broadcast(json.dumps({"t": "memory", "v": self.memory.version}))


def build_app(hub: Hub) -> FastAPI:
    @asynccontextmanager
    async def lifespan(_app):
        hub.loop = asyncio.get_running_loop()
        threading.Thread(target=hub.worker, daemon=True, name="perception").start()
        if hub.depth is not None:
            threading.Thread(target=hub.depth_worker, daemon=True, name="depth").start()
        tick = asyncio.create_task(hub.ticker())
        yield
        hub.stop.set()
        tick.cancel()
        hub.recorder.stop()
        if hub.memory:
            hub.memory.save(force=True)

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
                        hub.depth_event.set()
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
                elif t == "memory" and msg.get("forget") and hub.memory:
                    hub.memory.forget()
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

    @app.get("/api/memory")
    def memory_summary():
        return hub.memory.summary() if hub.memory else {"room": "memory off", "items": [], "counts": {}}

    if hub.memory:
        app.mount("/memory/thumbs", StaticFiles(directory=hub.memory.thumbs), name="thumbs")
    app.mount("/", StaticFiles(directory=ROOT / "dashboard", html=True), name="dashboard")
    return app


def main():
    ap = argparse.ArgumentParser(description="cam-rover brain")
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--model", default=str(ROOT / "brain" / "models" / "yolo11n-320.onnx"))
    ap.add_argument("--conf", type=float, default=0.35)
    ap.add_argument("--threads", type=int, default=2, help="detector threads")
    ap.add_argument("--no-detector", action="store_true", help="no object detection")
    ap.add_argument("--depth-model", default=str(ROOT / "brain" / "models" / "depth-anything-v2-metric-indoor-small.onnx"))
    ap.add_argument("--depth-size", default="196x252", help="depth input HxW (multiples of 14); bigger = slower, finer")
    ap.add_argument("--depth-threads", type=int, default=2)
    ap.add_argument("--no-depth", action="store_true", help="no depth estimation")
    ap.add_argument("--memory-dir", default=str(ROOT / "brain" / "memory"), help="room memory location")
    ap.add_argument("--no-memory", action="store_true", help="no room memory (nothing is novel)")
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
    depth_est = None
    if not args.no_depth:
        if Path(args.depth_model).exists():
            h, w = (int(v) for v in args.depth_size.lower().split("x"))
            depth_est = depth.DepthEstimator(args.depth_model, (h, w), threads=args.depth_threads)
            log.info("depth %s, input %s", args.depth_model, depth_est.size)
        else:
            log.warning("depth model %s not found: no depth (run tools/export_depth.sh)", args.depth_model)
    memory = None if args.no_memory else RoomMemory(Path(args.memory_dir), names)
    if memory:
        log.info("room memory %s: %d objects", args.memory_dir, len(memory.items))
    hub = Hub(detector, names, depth_est, memory)
    uvicorn.run(build_app(hub), host=args.host, port=args.port, log_level="warning", ws_max_size=1 << 21)


if __name__ == "__main__":
    main()
