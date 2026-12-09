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

## Steering planner: Auto mode is an explorer
![Explorer](img/planner.svg)

Goal: wander through the whole room, curious about new things, without ever driving at something closer than 50 cm
or into people.

**Looking.** The view is split into **9 sectors** (left to right). Each gets the nearest obstacle distance from the
depth model (a horizontal band of the depth map, so the floor right in front doesn't count). A sector is only as
clear as its neighbours, so a gap must be wide enough for the car. Anything closer than **0.5 m** blocks a sector.
Without depth it falls back to the three depth columns, then to the floor-colour estimate.

**People.** Person boxes (widened by a margin) are merged into groups where they overlap. If there are gaps between
groups at least 12 % of the image wide, it aims at the **widest gap**. Sectors covered by people are penalised, the
car runs at half speed with anyone closer than 1.5 m, and it **waits** if someone is closer than 0.5 m in its path.

**Choosing a direction.** The aim (first that applies): gap between people › an object to investigate › a curious
turn › a slowly drifting random bias. Every open sector is scored
`clearance + closeness to the aim − people in it − a little for turning`, and the best one wins. Speed scales with
the clearance of that sector, drops when turning and near people, and is capped at `maxThrottle` (0.4).

**Curiosity and coverage.**
- *Curious turn*: every 6–20 s (random) it picks a new random direction for 1–3 s.
- *Look around*: every 45–90 s it turns slowly for 4 s, flipping direction if that side is blocked.
- *Investigate*: when the brain's room memory marks an object as **novel** (not inspected yet), the car heads for it,
  slows on approach, stops at 0.9 m to "inspect" for 1.5 s, then turns away. Cooldown 20 s; gives up after 15 s.
- *Escape*: no open sector ⇒ hard turn toward the roomier side, creeping only if that side is open; after 4 s it
  counts as stuck, pauses and tries a new direction.
- Coverage comes from randomness plus bouncing off obstacles (like robot vacuums): in a closed room every spot is
  reached in the long run. There is **no map** yet, because the car has no odometry. An IMU on the free I2C pins or
  wheel feedback from the drive controller on GPIO47 would allow position tracking, a coverage map and
  frontier-based exploration.

A 10-minute simulated run in an open room (unit test) gives balanced left / right turning, ~8 look-arounds and
~45 curious turns. Randomness comes from a seeded xorshift generator (hardware RNG seed on the car), so tests are
repeatable.

Tunables live in `planner::Config`:

| Parameter | Default | Meaning |
|---|---|---|
| maxThrottle | 0.40 | Auto speed cap |
| staleMs | 500 | inputs older than this ⇒ stop |
| stopM / clearM | 0.50 / 2.0 m | sector closer than this is blocked / this far is fully clear |
| personStopM, personStopY | 0.5 m, 0.82 | person in the corridor this close (or box this low) ⇒ wait |
| personSlowM, personSlowY | 1.5 m, 0.55 | ⇒ half speed |
| personMargin / minGap | 0.03 / 0.12 | widen person boxes / narrowest gap worth aiming for (image fraction) |
| wClear / wBias / wPeople / wStraight | 1.0 / 0.7 / 1.5 / 0.15 | sector scoring weights |
| curiousMinMs–MaxMs, curiousTurn… | 6–20 s, 1–3 s | random new directions |
| lookMinMs–MaxMs / lookDurMs | 45–90 s / 4 s | look-arounds |
| inspectM / inspectMs | 0.9 m / 1.5 s | how close and how long to inspect a novel object |
| investigateTimeoutMs / CooldownMs | 15 s / 20 s | give up / wait before the next investigation |
| escapeMaxMs / stuckMs | 4 s / 1.5 s | escape duration before "stuck", pause |
| wanderSigma | 0.6 | strength of the random drift |
| creep | 0.35 | fraction of maxThrottle while turning hard or looking around |
| steerRate / throttleRiseRate | 0.15 / 0.05 | per-tick smoothing |

Manual mode keeps the assist rules: it stops for a person within 0.5 m in the path, and for a blocked centre when
steering straight.

## Room memory (`brain/rover_brain/memory.py`)
- Every non-moving object the detector sees (people and animals excluded, confidence ≥ 0.5) is matched against the
  memory by **class + appearance** (hue/saturation histogram of its box, correlation ≥ 0.7). Unmatched ⇒ new entry.
- An object is **novel** until inspected: seen closer than 1.2 m, or seen 40 times (for things the car can't reach).
  It must be seen 3 times first, so one-frame false detections aren't chased. Novel flags go to the car.
- The best (largest) view of each object is kept as a thumbnail. Memory survives restarts (`brain/memory/room.json`).
- **Room guess**: weighted cues per room type (couch + tv ⇒ living room, bed ⇒ bedroom, laptop + keyboard ⇒ office,
  refrigerator + oven ⇒ kitchen, dining table ⇒ dining room, toilet ⇒ bathroom).
- Limits: no positions (no odometry), so identical-looking objects of one class merge into one entry, and an object
  seen under very different light may be stored twice.

## Brain (`brain/rover_brain/`)
| File | Role |
|---|---|
| `server.py` | FastAPI app: `/ws/car`, `/ws/ui`, static dashboard; perception worker thread on the newest frame only |
| `detector.py` | YOLO (v8/11 ONNX) on ONNX Runtime CPU: letterbox, decode, batched NMS |
| `depth.py` | Depth Anything V2 Metric Indoor Small (ONNX): depth map, per-column and per-box distance, colour view |
| `freespace.py` | floor-colour + edge based free-space per column (fallback when there is no depth) |
| `memory.py` | room memory: recognise objects again, novelty, thumbnails, room guess |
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
  - **per sector**: the same, in 9 vertical sectors, which is what the explorer steers by.
- On the car, depth distances **replace** the floor-colour estimate (which is easily fooled by patterned floors).
- The dashboard gets a colourised depth JPEG (binary frame with magic `RD`) for the Depth / Blend views.

## Free-space estimate (fallback)
Used by the car when no fresh depth is available.

1. Downscale to 160×120, Lab colour, take the bottom-centre patch as the floor reference.
2. Pixels close to that colour and without strong edges are "floor"; detected objects are never floor.
3. For each image column, measure how far floor runs up from the bottom without a break (lower 55 % of the image).
4. Report the 25th percentile per third ⇒ `free = [left, centre, right]`, 0 = blocked, 1 = clear.

Blind spots: an object already touching the bumper becomes the reference, strongly patterned floors, glass. A
time-of-flight distance sensor on the car is the planned fix.
