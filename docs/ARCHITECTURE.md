# Architecture

![System overview](img/architecture.svg)

## Principle: the car decides, the PC describes
The ESP32-S3 can stream video well but cannot run a general object detector fast enough. So perception runs on the
PC, and the **decision** stays on the car. The PC never sends steering commands in Auto mode; it sends what it sees.
If the PC, the network or the detector fails, the car notices (link down / stale data) and stops on its own.

## Firmware (`firmware/`)
| File | Role |
|---|---|
| `src/main.cpp` | setup, serial console, 20 Hz planner task (core 0) |
| `src/camera.cpp` | OV2640 init (frame buffers in PSRAM, "grab latest") |
| `src/link.cpp` | WebSocket client to the brain: frames out, perception / commands in, telemetry at 5 Hz |
| `src/net.cpp` | WiFi station, setup access point, status/setup page (:80), MJPEG stream (:81) |
| `src/car_out.cpp` | UART line to the drive controller |
| `src/settings.cpp` | persistent settings (NVS) |
| `lib/planner/` | steering logic, pure C++ so it is unit-tested on the PC (`test/`) |

Streaming runs in the Arduino loop; the planner has its own task so a slow frame send can never delay a stop.

## Perception loop
![Perception loop](img/loop.svg)

## Steering planner
![Planner](img/planner.svg)

Coordinates are normalised to the image (0..1, origin top-left). A detection's **bottom edge** (y2) is used as a
distance proxy: with a fixed camera height and tilt, lower in the image means closer. The **corridor** is the band
x = 0.30–0.70 the car drives through. Tunables live in `planner::Config`:

| Parameter | Default | Meaning |
|---|---|---|
| maxThrottle | 0.40 | Auto speed cap |
| staleMs | 500 | inputs older than this ⇒ stop |
| corridorL / corridorR | 0.30 / 0.70 | driving corridor |
| personStopY / personSlowY | 0.60 / 0.42 | person bottom edge ⇒ stop / slow |
| obstacleNearY | 0.72 | other object this close and central ⇒ centre blocked |
| freeStop | 0.30 | free-space column below this = blocked |
| depthStopM / depthClearM | 0.35 / 1.50 m | column distance ⇒ blocked / fully clear (with depth) |
| personStopM / personSlowM | 1.0 / 1.8 m | person in the corridor ⇒ stop / slow (with depth) |
| steerGain / avoidGain | 1.4 / 0.6 | steering toward free space / away from objects |
| steerRate / throttleRiseRate | 0.15 / 0.05 | per-tick smoothing |

## Brain (`brain/rover_brain/`)
| File | Role |
|---|---|
| `server.py` | FastAPI app: `/ws/car`, `/ws/ui`, static dashboard; perception worker thread on the newest frame only |
| `detector.py` | YOLO (v8/11 ONNX) on ONNX Runtime CPU: letterbox, decode, batched NMS |
| `depth.py` | Depth Anything V2 Metric Indoor Small (ONNX): depth map, per-column and per-box distance, colour view |
| `freespace.py` | floor-colour + edge based free-space per column (fallback when there is no depth) |
| `recorder.py` | `datasets/<session>/frames/*.jpg` + `index.jsonl` |
| `protocol.py` | binary frame header, perception message |

Browsers get frames through a small drop-oldest queue per client, so a slow tab can't back-pressure the car.

## Depth (Depth Anything V2, metric indoor)
- Model: [depth-anything/Depth-Anything-V2-Metric-Indoor-Small-hf](https://huggingface.co/depth-anything/Depth-Anything-V2-Metric-Indoor-Small-hf)
  (24.8 M parameters), exported to ONNX by `brain/tools/export_depth.sh`. Output: distance in metres per pixel.
- Runs in its own thread on the newest frame: ~360 ms at the default 252×196 input on an i7-3632QM, ~3 per second
  while detection keeps running at 15 fps.
- Each perception message carries the newest depth result if it is less than 1 s old:
  - **per column**: 10th-percentile distance in the left / centre / right third of a horizontal band (rows 30–72 %).
    The bottom rows are skipped because the floor just ahead is always close.
  - **per object**: 25th-percentile distance inside the central part of each detection box.
- On the car, when depth is fresh, column clearance = (distance − 0.35 m) / (1.5 m − 0.35 m), clamped to 0..1, and it
  **replaces** the floor-colour estimate (which is easily fooled by patterned floors). Person distance < 1 m stops,
  < 1.8 m slows, in addition to the box-position rule.
- The dashboard gets a colourised depth JPEG (binary frame with magic `RD`) for the Depth / Blend views.

## Free-space estimate (fallback)
Used by the car when no fresh depth is available.

1. Downscale to 160×120, Lab colour, take the bottom-centre patch as the floor reference.
2. Pixels close to that colour and without strong edges are "floor"; detected objects are never floor.
3. For each image column, measure how far floor runs up from the bottom without a break (lower 55 % of the image).
4. Report the 25th percentile per third ⇒ `free = [left, centre, right]`, 0 = blocked, 1 = clear.

Blind spots: an object already touching the bumper becomes the reference, strongly patterned floors, glass. A
time-of-flight distance sensor on the car is the planned fix.
