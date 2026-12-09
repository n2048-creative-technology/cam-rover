# cam-rover — ideas & architecture (draft 1, 2026-12-09)

A self-driving car built on the **diymore ESP32-S3-WROOM CAM** (ESP32-S3-N16R8, OV2640, TF card, external antenna),
with a live web dashboard that shows the camera, what the car sees, and its telemetry.

## 1. The one real constraint

The ESP32-S3 can **stream** camera frames well, but it **can't** run a general object detector
("person, dog, chair, car…") at a useful frame rate. So the design splits the work:

| Tier | Where | Job | Must keep working without WiFi? |
|------|-------|-----|------|
| 0 Reflex | ESP32-S3 | Distance-sensor emergency stop, motor watchdog (stop if no command for 300 ms), speed limits | **Yes** |
| 1 Edge vision (optional) | ESP32-S3 | Small on-device model: ESP-DL pedestrian/face detection or an Edge Impulse FOMO model (96×96, a few classes) | Yes, as a fallback |
| 2 Brain | PC on the LAN | YOLO-class detector (80 COCO classes), free-space / obstacle estimation, driving behaviours, recording | No (car falls back to tier 0/1 and stops) |
| 3 Dashboard | Browser | Video + overlays, telemetry, manual drive, mode switch, E-STOP | — |

**Safety does not depend on WiFi.** Vision decides where to go; a distance sensor on the ESP decides when to stop.

### Why the camera alone isn't enough for obstacles
A single camera gives no depth. It's good at *what* something is, poor at *how far away* it is,
and blind to glass, plain walls and dark floors. Add at least one time-of-flight sensor:
- **VL53L1X** (single-zone, up to 4 m, I2C): cheap, good front bumper.
- **VL53L5CX** (8×8 zone grid, I2C): a tiny depth image; far better for "is left or right free?".

## 1b. Decided (2026-12-09)
- **The ESP makes the steering decisions.** The PC only does perception and sends back what it sees.
- The car is already built and driven by its own controller. The ESP sends it steer/throttle over UART (docs/PROTOCOL.md);
  this output stays off until that controller is ready to listen.
- Python brain, Arduino firmware on PlatformIO.

- **Depth Anything V2 Metric Indoor Small** added on the brain (2026-12-09): ~3 Hz metric depth, used by the planner
  for per-column and per-object distances. A ToF sensor is still the plan for a hardware-level stop.

- **Explorer** (2026-12-09): Auto mode wanders the room (9-sector steering, 0.5 m rule, gaps between people,
  random curious turns, look-arounds), investigates novel objects from the brain's room memory and guesses the
  room type. Next enabler: odometry (IMU or wheel feedback) for a real map and coverage tracking.

## 2. Data flow

```
 ESP32-S3 (car)                         PC "brain" (LAN)                     Browser(s)
 ┌─────────────────────┐  WebSocket    ┌──────────────────────────┐  WS    ┌──────────────┐
 │ OV2640 → JPEG frames├──────────────►│ ingest → detector (ONNX) │───────►│ video canvas │
 │ telemetry JSON 10Hz ├──────────────►│ behaviour / planner      │───────►│ + box overlay│
 │ motor driver ◄──────┤◄── commands ──┤ recorder (frames+labels) │◄───────┤ joystick/ESTOP│
 │ ToF / IMU / battery │               │ serves the dashboard     │        └──────────────┘
 └─────────────────────┘               └──────────────────────────┘
```

- **The ESP connects out to the brain** over one WebSocket (binary = JPEG frame, text = telemetry/commands).
  One link, one place to measure latency, and any number of browsers can watch without loading the ESP.
- **Boxes are drawn in the browser, not burned into the video.** Video stays at camera rate (~20–25 fps at QVGA)
  while detections arrive at inference rate (~5–15 fps), each tagged with the frame id it belongs to.
- **Fallback:** the ESP also serves a minimal MJPEG page at `http://<car>/` for bring-up and debugging with no PC.

Expected loop latency: frame over WiFi 30–80 ms + inference 70–150 ms + command 10 ms ≈ **150–250 ms**.
That is fine at walking speed (≤0.5 m/s) and is the reason tier 0 exists.

## 3. Detection on this PC (i7-3632QM, no NVIDIA GPU)

Ballpark CPU figures, to be measured on this machine:
- **YOLO11n / YOLOv8n via ONNX Runtime @ 320 px**: ~6–12 fps. 80 classes, good enough for person/pet/chair/bottle/car.
- Options to go faster: 256 px input, run only every 2nd frame, OpenVINO runtime, or a small model trained on the classes we care about.
- Monocular depth (MiDaS-small / Depth-Anything-small): probably 1–3 fps here; nice for the dashboard, too slow to steer by.

**Obstacle detection without a depth sensor (cheap heuristics, combine with ToF):**
- Bottom edge of a detected box → rough distance (lower in the image = closer, since the camera is at a fixed height and tilt).
- Floor / free-space segmentation: split the lower third of the image into left / centre / right columns and score how
  "floor-like" each one is (colour + texture compared with a learned floor patch). Gives a steer-left / steer-right signal.

## 4. Dashboard (first version)

- **Live view**: video, boxes with labels and confidence, a free-space strip along the bottom, nearest-obstacle distance.
- **Telemetry**: camera fps, inference fps, end-to-end latency, WiFi RSSI, free heap/PSRAM, chip temperature, battery
  voltage/current, motor outputs, IMU heading. Sparklines for the last 60 s.
- **Control**: mode switch (Manual / Assisted / Autonomous), on-screen joystick + arrow keys + gamepad (browser Gamepad API),
  speed limit slider, **big E-STOP** (also on the space bar).
- **Detections log**: timeline of "person seen at 14:02:11, 1.2 m, centre" with thumbnails.
- **Camera settings**: resolution, JPEG quality, brightness, AWB, flip/mirror, LED.
- **Recording**: save frames + detections + driving commands for building our own dataset later.

## 5. Driving behaviours, in the order we'd build them

1. **Teleop + safety stop**: drive from the dashboard, ESP stops itself at <25 cm or on link loss.
2. **Assisted**: you steer, car refuses to drive into obstacles and slows near people.
3. **Wander / avoid**: drive forward, turn toward the freest column, back off when blocked.
4. **Person-aware**: stop when a person is in the path; optional "follow me" (keep the person box centred and at a set size).
5. **Learn from you**: record your joystick + frames, train a small steering network (DonkeyCar-style behavioural cloning).
6. **Custom detector**: fine-tune on recorded frames for things in your space (doors, cables, your pets, charging dock).

## 6. Hardware notes and open points

**Board (verify against diymore docs, these are the common ESP32-S3-CAM / Freenove-compatible values):**
- Camera: XCLK 15, SIOD 4, SIOC 5, D0–D7 = 11, 9, 8, 10, 12, 18, 17, 16, VSYNC 6, HREF 7, PCLK 13.
- TF card (SDMMC 1-bit): CLK 39, CMD 38, D0 40. GPIO 35–37 are taken by the octal PSRAM.
- Native USB on GPIO 19/20 (the board enumerated as 303a:4001 here). Many of these boards have a 2nd USB-C with a UART chip.
- **Free pins are scarce**: roughly 1, 2, 14, 21, 41, 42, 47, plus 43/44 (UART0) and strapping pins 0/3/45/46. Budget them:
  - 2 pins → **I2C bus** for ToF + IMU + battery monitor (INA219) — all on the same two wires.
  - 4 pins → **DRV8833** (two DC motors, PWM on all four inputs), or
  - 2 pins → **UART to a separate motor/safety MCU** (e.g. one of the XIAO ESP32-C3s), which frees the S3 for camera + WiFi
    and makes the safety stop independent of camera crashes. **← recommended**
- Power: WiFi + camera peaks ~500 mA; motors cause brown-outs and resets. Separate buck regulator for the logic,
  common ground, bulk capacitor near the board.
- External antenna: check whether the antenna selector resistor is set to the IPEX connector.

**Things to decide:**
- Chassis: 2-wheel differential + caster, 4WD skid-steer, or RC car with servo steering?
- Motor driver / motors you already have.
- Brain language: **Python** (FastAPI + ONNX Runtime; quickest for vision/ML) or **Rust** (axum + ort; faster, one binary).
- Firmware framework: **Arduino-ESP32 3.x on PlatformIO** (quick; esp32-camera + WebSockets libs) or ESP-IDF (needed for ESP-DL).

## 7. Proposed repo layout

```
cam-rover/
  firmware/        PlatformIO project (board: esp32-s3-devkitc-1, 16 MB flash, OPI PSRAM)
  brain/           PC server: ingest, inference, control loop, recorder, serves the dashboard
  dashboard/       Web UI (static; served by brain)
  docs/            this file, wiring, protocol spec
  datasets/        recorded sessions (git-ignored)
```

## 8. First milestones

- **M0 bring-up**: identify the board (esptool chip info, PSRAM 8 MB, flash 16 MB), camera test sketch, MJPEG page on the ESP.
- **M1 link**: ESP → brain WebSocket with frames + telemetry; dashboard shows live video and stats. No motors yet.
- **M2 eyes**: YOLO on the brain, boxes on the dashboard, measured fps/latency on this PC.
- **M3 wheels**: motors + ToF + watchdog, teleop from the dashboard with safety stop.
- **M4 autonomy**: assisted mode, then wander/avoid, then person-aware.

## 9. Machine notes
- UFW is active on this PC: the ESP connecting **in** to the brain needs a rule, e.g. `ufw allow from 192.168.178.0/24 to any port 8765 proto tcp`.
- Serial access: see the ESP32 serial-flashing notes (uucp group / newgrp; PlatformIO at ~/.platformio/penv/bin/pio).
- Keep everything (models, datasets, venvs) on /mnt/data.
