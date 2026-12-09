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
| steerGain / avoidGain | 1.4 / 0.6 | steering toward free space / away from objects |
| steerRate / throttleRiseRate | 0.15 / 0.05 | per-tick smoothing |

## Brain (`brain/rover_brain/`)
| File | Role |
|---|---|
| `server.py` | FastAPI app: `/ws/car`, `/ws/ui`, static dashboard; perception worker thread on the newest frame only |
| `detector.py` | YOLO (v8/11 ONNX) on ONNX Runtime CPU: letterbox, decode, batched NMS |
| `freespace.py` | floor-colour + edge based free-space per column |
| `recorder.py` | `datasets/<session>/frames/*.jpg` + `index.jsonl` |
| `protocol.py` | binary frame header, perception message |

Browsers get frames through a small drop-oldest queue per client, so a slow tab can't back-pressure the car.

## Free-space estimate
1. Downscale to 160×120, Lab colour, take the bottom-centre patch as the floor reference.
2. Pixels close to that colour and without strong edges are "floor"; detected objects are never floor.
3. For each image column, measure how far floor runs up from the bottom without a break (lower 55 % of the image).
4. Report the 25th percentile per third ⇒ `free = [left, centre, right]`, 0 = blocked, 1 = clear.

Blind spots: an object already touching the bumper becomes the reference, strongly patterned floors, glass. A
time-of-flight distance sensor on the car is the planned fix.
