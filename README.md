# cam-rover

A camera "brain" for a self-driving car, built on a **diymore ESP32-S3-WROOM CAM** (ESP32-S3-N16R8, OV2640).
The ESP32 streams its camera to a PC, gets back what the PC sees (people, objects, free floor), and **decides the
steering itself**. The decisions go to the car's existing drive controller over UART. A web dashboard shows
everything live and lets you drive manually.

![System overview](docs/img/architecture.svg)

![Dashboard](docs/img/dashboard.png)
*Dashboard in "Blend" view (key **D** toggles depth), fed by `brain/tools/fake_car.py` with a sample photo:
detections with distances (★ = novel, not inspected yet), depth tint, obstacle distance in 9 directions, room memory,
telemetry, controls.*

## What it does
- **Live video** from the car at 320×240 / 15 fps, with detection boxes drawn in the browser.
- **Object detection** (YOLO11n, 80 COCO classes) on the PC CPU: ~30 ms per frame, every frame processed.
- **Depth** (Depth Anything V2 Metric Indoor Small) at ~3 Hz: real distances in metres, per column (nearest
  obstacle left / centre / right) and per detected object ("person 82% · 1.4 m"), plus a colour depth view.
- **Free-space estimate** (floor colour) as a fallback when depth is missing or stale.
- **Steering decisions on the ESP32** at 20 Hz, in three modes:
  - **Stop** (default at boot),
  - **Manual**: dashboard joystick / keyboard / gamepad, with a person-ahead and blocked-path stop,
  - **Auto = explorer**: steers into the most open of 9 directions, never toward anything closer than 50 cm,
    aims through the widest gap between people (waits if someone is < 0.5 m ahead), and wanders with random
    curious turns and look-arounds so it covers the whole room over time.
- **Curiosity + room memory**: objects the car hasn't inspected yet are "novel"; it drives up to them, pauses to
  look, then moves on. The brain remembers static objects (by class + appearance, with thumbnails, kept across
  restarts) and guesses the room type ("looks like an office / study (laptop, keyboard, mouse)").
- **Fail-safe**: losing the PC, stale data (> 0.5 s), or a person close ahead ⇒ throttle 0.
- **UART output** to the drive controller (`$D,seq,steer,throttle,mode*CS`), off until you enable it.
- **Recording** of frames + perception + decisions for training later.

Measured on the real board (home WiFi, RSSI −58 dBm): capture → perception back on the car **51–53 ms median**,
detection on every frame (15 fps, ~35 ms), depth ~3 fps (~360 ms at 252×196) on an i7-3632QM without GPU.

![Perception loop](docs/img/loop.svg)

## Repository
| Path | What |
|---|---|
| `firmware/` | ESP32-S3 firmware (PlatformIO, Arduino). `lib/planner/` is the steering logic, unit-tested on the PC. |
| `brain/` | PC side (Python, uv): detection, free-space, recorder, WebSocket hub, serves the dashboard. |
| `dashboard/` | Web UI, plain HTML/JS, no build step. |
| `docs/` | [Setup](docs/SETUP.md) · [Wiring](docs/WIRING.md) · [Architecture](docs/ARCHITECTURE.md) · [Protocol](docs/PROTOCOL.md) · [Ideas & roadmap](docs/IDEAS.md) |

## Quick start
~~~bash
# PC brain (Python 3.12 via uv)
cd brain
uv sync
tools/export_model.sh                 # once: downloads YOLO11n and exports models/yolo11n-320.onnx
tools/export_depth.sh                 # once: exports Depth Anything V2 Metric Indoor Small to ONNX
uv run python -m rover_brain          # dashboard: http://localhost:8765/

# Firmware (board on its CH340 "UART" USB-C port)
cd firmware
pio run -t upload                     # PlatformIO; see docs/SETUP.md
~~~
Then give the board your WiFi and the PC's IP: join the **CamRover-XXXX** access point (password `camrover123`) and
open http://192.168.4.1/, or use the serial console. Full steps in [docs/SETUP.md](docs/SETUP.md).

No car at hand? `uv run python tools/fake_car.py --source 0` streams the laptop webcam as if it were the car.

## Status
| Milestone | State |
|---|---|
| M0 board bring-up (camera, PSRAM, flash) | ✅ |
| M1 link car ⇄ brain, dashboard video + telemetry | ✅ |
| M2 detection + free-space, overlays | ✅ |
| Depth Anything V2 (metric) distances, depth view, depth-aware planner | ✅ |
| Explorer: 9-sector steering, 50 cm rule, gaps between people, curiosity, room memory | ✅ (firmware 0.3; simulated, not driven yet) |
| Room map / coverage tracking | needs odometry (IMU or wheel feedback) |
| Steering planner on the ESP + safety rules + unit tests | ✅ |
| M3 drive controller listens to the UART decisions | ⏳ waiting on the controller side |
| Distance sensor (VL53L5CX) as a hardware safety stop | planned |
| Person following, behaviour cloning, custom detector | planned ([IDEAS](docs/IDEAS.md)) |

## Notes
- Ultralytics YOLO11 weights are AGPL-3.0. Depth Anything V2 Small models are Apache-2.0 (the larger variants are
  CC-BY-NC-4.0). Model files are not committed; the export scripts download them.
- Depth Anything's metric output is an estimate from a single image: good for "near / far / which side is open",
  not a substitute for a range sensor. Accuracy drops with a smaller input (`--depth-size`).
- Camera-only perception has blind spots (glass, plain walls, an obstacle already at the bumper). Treat Auto mode as
  experimental until a distance sensor is added.
