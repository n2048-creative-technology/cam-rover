# cam-rover protocol (v1)

## Roles
- **Car (ESP32-S3)**: captures frames, **makes the steering decision** (firmware/lib/planner), sends it to the drive controller.
- **Brain (PC)**: perception only — object detection + free-space. It never steers; it sends what it sees.
- **Dashboard (browser)**: watches everything; in Manual mode it sends joystick input, which the car still filters (assist stops).

## Car ⇄ brain: WebSocket ws://<brain>:8765/ws/car (the car connects out)

Binary, car → brain: one camera frame
| bytes | field |
|---|---|
| 0–1 | magic "RF" |
| 2 | version (1) |
| 3 | flags (0) |
| 4–7 | frame id, u32 LE |
| 8–11 | car clock at capture, ms, u32 LE |
| 12–13 / 14–15 | width / height, u16 LE |
| 16… | JPEG |

Text (JSON), car → brain:
- {"t":"hello","fw","mac","camera","ip"} on connect
- {"t":"tel", ...} at 5 Hz: up, rssi, heap, psram, temp, tx_fps, frame_kb, loop_ms (capture → perception back), perc_age,
  mode, steer, throttle, reason, carout, carout_n, fsize, quality, fps, vflip, hmirror

Text, brain → car:
- {"t":"perc","f":<frame id>,"ts":<car ms of that frame>,"d":[[cls,conf%,x1,y1,x2,y2],…],"free":[l,c,r],"ms":<infer ms>}
  — coordinates and free space are 0..1000. Classes are COCO ids (0 = person).
- forwarded from the dashboard: {"t":"mode","mode":"stop|manual|auto"}, {"t":"drive","steer":-1..1,"throttle":0..1},
  {"t":"cam","framesize","quality","fps","vflip","hmirror"}, {"t":"carout","on":bool}

## Brain ⇄ browser: ws://<brain>:8765/ws/ui
Brain relays frames (same binary format), "tel", "perc", "hello", plus {"t":"brain", car, uis, infer_ms, infer_fps,
rx_fps, detector, recording, rec_frames} at 1 Hz. Browser sends mode/drive/cam/carout (forwarded) and {"t":"record","on"}.

## Safety rules (enforced on the car)
- Boot mode is **stop**. Losing the brain link forces **stop**.
- Auto: perception older than 500 ms ⇒ throttle 0. Manual: no joystick message for 500 ms ⇒ throttle 0.
- Person box in the driving corridor with bottom edge below 60 % of the image height ⇒ stop (also in Manual).
- Throttle drops instantly, rises at most 0.05 per 50 ms tick.

## Car output: UART to the drive controller (TX GPIO21, RX GPIO47, 115200 8N1) — off until enabled
20 Hz, one line per decision, checksum = XOR of the characters between '$' and '*':

    $D,<seq>,<steer -1000..1000>,<throttle 0..1000>,<mode 0=stop 1=manual 2=auto>*HH\r\n
    e.g. $D,1532,-250,300,2*5C

The controller should treat >200 ms without a valid line as stop. Enable from the dashboard or the serial console
(carout on). 3.3 V logic: use a level shifter if the controller is 5 V.
