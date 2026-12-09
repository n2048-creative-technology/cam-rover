# Wiring

![Wiring](img/wiring.svg)

## Car ⇄ drive controller
| ESP32-S3 CAM | Drive controller | Notes |
|---|---|---|
| GPIO21 (TX) | RX | steering decisions, 115200 8N1, 3.3 V logic |
| GPIO47 (RX) | TX | optional, reserved for controller feedback (not used yet) |
| GND | GND | always connect |

The output is a text line at 20 Hz (format in [PROTOCOL.md](PROTOCOL.md)). It stays **off** until enabled from the
dashboard or with `carout on`. The controller should stop the car if it gets no valid line for 200 ms.

**5 V controllers** (e.g. Arduino Uno): the ESP's 3.3 V TX is normally read fine by a 5 V input, but the controller's
5 V TX must **not** go straight into GPIO47. Use a level shifter, or a divider (e.g. 2.2 kΩ / 3.3 kΩ), or leave it unconnected.

## Power
- Feed the board **5 V** from its own buck converter (≥ 2 A) off the car battery. WiFi + camera peak around 500 mA.
- Do not take 5 V from the motor driver's regulator: motor current spikes brown out the ESP32 and it resets.
- All grounds common. Add a 470–1000 µF capacitor near the board's 5 V pin if you see resets under load.
- While developing, powering from the USB-C port is fine (do not connect both USB 5 V and the buck at the same time
  unless the board has a diode between them).

## Board pin map (diymore ESP32-S3-WROOM CAM)
Same camera wiring as the Espressif ESP32-S3-EYE / Freenove ESP32-S3 CAM; confirmed by the camera initialising.

| Function | GPIO |
|---|---|
| Camera XCLK / SIOD / SIOC | 15 / 4 / 5 |
| Camera D0–D7 (Y2–Y9) | 11, 9, 8, 10, 12, 18, 17, 16 |
| Camera VSYNC / HREF / PCLK | 6 / 7 / 13 |
| TF card (SDMMC 1-bit) CLK / CMD / D0 | 39 / 38 / 40 (not used yet) |
| Octal PSRAM | 35, 36, 37 — **never use** |
| Native USB D− / D+ | 19 / 20 |
| UART0 (CH340, console + flashing) | 43 / 44 |
| Car UART TX / RX | **21 / 47** |
| Free for sensors | 14, 41, 42 (e.g. I2C for a VL53L5CX distance sensor), 1, 2 |
| Strapping pins (avoid) | 0, 3, 45, 46 |

## Mounting
- Camera at the front, as high as practical, tilted slightly down so the bottom ~third of the image is floor just
  ahead of the bumper: the free-space estimate uses the bottom-centre patch as its floor reference.
- Keep the camera ribbon away from motor wires.
- Use the external IPEX antenna if the board's antenna selector is set to it (check the small 0 Ω resistor near the
  antenna connector); otherwise the PCB antenna is used.
