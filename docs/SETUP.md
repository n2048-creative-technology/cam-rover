# Setup

## 1. Prerequisites (PC)
- Linux PC on the same network as the car. Tested on an i7-3632QM (AVX, no AVX2, no GPU).
- [uv](https://docs.astral.sh/uv/) (Python 3.12 is fetched automatically).
- [PlatformIO](https://platformio.org/) Core (`pio`). Here it lives at `~/.platformio/penv/bin/pio`.
- Your user needs access to serial ports (on Arch: group `uucp`; Debian/Ubuntu: `dialout`).

## 2. Brain (PC)
~~~bash
cd brain
uv sync
tools/export_model.sh        # once; builds a throw-away torch venv in .venv-export (~1 GB) and writes models/yolo11n-320.onnx
uv run python -m rover_brain # serves http://0.0.0.0:8765/
~~~
Options: `--model PATH`, `--conf 0.35`, `--threads N`, `--no-detector` (free-space only), `--port`.

Firewall: the car connects **in** to the PC on port 8765.
~~~bash
sudo ufw allow from 192.168.178.0/24 to any port 8765 proto tcp     # adjust to your LAN
~~~

## 3. Firmware (ESP32-S3)
Connect the board's **CH340 "UART" USB-C** port (shows up as `/dev/ttyUSB0`).
~~~bash
cd firmware
pio run -t upload            # build + flash (460800 baud; 921600 corrupts on the CH340)
pio device monitor           # serial console, 115200
~~~
The board is configured as `esp32-s3-devkitc-1` with `qio_opi` memory (16 MB QIO flash + 8 MB octal PSRAM).

## 4. Point the car at your WiFi and the brain
Settings are stored in flash (NVS) and survive reflashing.

**A. Setup page.** With no WiFi saved (or after 20 s without a connection) the board opens an access point
**CamRover-XXXX**, password `camrover123`. Join it, open http://192.168.4.1/, fill in WiFi SSID, password and the
brain's IP (port 8765), save. The board reboots and connects.

**B. Serial console** (115200):
| Command | Effect |
|---|---|
| `wifi "<ssid>" <password>` | save WiFi, reboot |
| `brain <pc-ip> [port]` | save brain address, reboot |
| `carout on` / `carout off` | enable / disable the UART output to the drive controller |
| `status` | chip, memory, camera, WiFi, link |
| `forget` | clear all settings |
| `reboot` | restart |

When connected, the board also serves its own page at `http://<car-ip>/` (status + setup) and a raw MJPEG stream
at `http://<car-ip>:81/stream`, handy without the brain.

## 5. Using the dashboard
Open `http://<pc>:8765/`.
- **E-STOP** button or **Space** ⇒ mode stop.
- **Stop / Manual / Auto** buttons set the car's mode (the car always boots in Stop).
- **Manual**: drag the pad, use **WASD / arrows**, or a gamepad (left stick steers, right trigger throttles,
  B / circle stops). The dashboard sends input at 10 Hz; if it stops (tab closed, network drop) the car stops within 0.5 s.
- **Camera**: resolution, JPEG quality, fps, flip / mirror (set flip to match how the camera is mounted).
- **Car link & data**: enable the UART output; record frames + perception + decisions to `datasets/<timestamp>/`.

## 6. Tests and tools
~~~bash
firmware/test/run.sh                                   # planner unit tests (g++)
cd brain && uv run python tools/fake_car.py --source 0 # webcam as a fake car; prints detections + latency
cd brain && uv run python tools/fake_car.py --source some.jpg --seconds 15
~~~

## 7. Troubleshooting
| Symptom | Check |
|---|---|
| Dashboard says car offline | `status` on the serial console: WiFi up? brain IP right? firewall rule on the PC? |
| `esptool` "Corrupt data" | lower the baud (`upload_speed` in platformio.ini), use a short USB cable |
| Port "doesn't exist" | missing serial-port permission (group `uucp` / `dialout`), re-login |
| Picture upside down | Camera panel ⇒ flip vertical, Apply |
| Auto mode stops all the time | check the free-space bars: the floor patch right in front of the car must be floor |
| Low fps | weak WiFi (RSSI below −70 dBm), use the IPEX antenna, lower resolution / quality |

## 8. Restoring the factory firmware
A backup of the original firmware is kept outside the repo (`backup/`, git-ignored). To restore:
~~~bash
esptool.py --port /dev/ttyUSB0 --baud 460800 write_flash 0 backup/factory-flash-<mac>-first6MB.bin
~~~
