#pragma once
#include <Arduino.h>

// Persistent settings (NVS namespace "rover"). Set over serial console, the setup page, or the dashboard.
struct Settings {
  String ssid, pass;
  String brainHost = "";
  uint16_t brainPort = 8765;
  uint8_t framesize = 5;    // framesize_t: 5 = QVGA 320x240, 8 = VGA 640x480
  uint8_t quality = 12;     // JPEG quality 4..63, lower = better
  uint8_t fps = 15;         // max frames/s sent to the brain
  bool vflip = false, hmirror = false;
  bool carOut = false;      // drive the car controller UART (off until the controller is ready)
  void load();
  void save() const;
};
extern Settings settings;
