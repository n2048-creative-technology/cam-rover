#include "camera.h"
#include "board_pins.h"
#include "settings.h"
#include <Arduino.h>

static bool s_ok = false;
static const char* s_name = "none";

bool cameraInit() {
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0;
  c.ledc_timer = LEDC_TIMER_0;
  c.pin_d0 = CAM_PIN_D0; c.pin_d1 = CAM_PIN_D1; c.pin_d2 = CAM_PIN_D2; c.pin_d3 = CAM_PIN_D3;
  c.pin_d4 = CAM_PIN_D4; c.pin_d5 = CAM_PIN_D5; c.pin_d6 = CAM_PIN_D6; c.pin_d7 = CAM_PIN_D7;
  c.pin_xclk = CAM_PIN_XCLK; c.pin_pclk = CAM_PIN_PCLK;
  c.pin_vsync = CAM_PIN_VSYNC; c.pin_href = CAM_PIN_HREF;
  c.pin_sccb_sda = CAM_PIN_SIOD; c.pin_sccb_scl = CAM_PIN_SIOC;
  c.pin_pwdn = CAM_PIN_PWDN; c.pin_reset = CAM_PIN_RESET;
  c.xclk_freq_hz = 20000000;
  c.pixel_format = PIXFORMAT_JPEG;
  c.frame_size = FRAMESIZE_SVGA;   // allocate for the largest size we allow, then drop down
  c.jpeg_quality = 10;
  c.fb_count = 2;
  c.fb_location = CAMERA_FB_IN_PSRAM;
  c.grab_mode = CAMERA_GRAB_LATEST;

  esp_err_t err = esp_camera_init(&c);
  if (err != ESP_OK) {
    Serial.printf("[cam] init failed: 0x%x\n", err);
    return false;
  }
  sensor_t* s = esp_camera_sensor_get();
  switch (s->id.PID) {
    case OV2640_PID: s_name = "OV2640"; break;
    case OV3660_PID: s_name = "OV3660"; break;
    case OV5640_PID: s_name = "OV5640"; break;
    default: s_name = "unknown"; break;
  }
  Serial.printf("[cam] sensor %s (PID 0x%02x)\n", s_name, s->id.PID);
  s_ok = true;
  cameraApplySettings();
  return true;
}

void cameraApplySettings() {
  if (!s_ok) return;
  sensor_t* s = esp_camera_sensor_get();
  uint8_t fs = settings.framesize;
  if (fs > FRAMESIZE_SVGA) fs = FRAMESIZE_SVGA;
  s->set_framesize(s, (framesize_t)fs);
  s->set_quality(s, constrain(settings.quality, 4, 63));
  s->set_vflip(s, settings.vflip ? 1 : 0);
  s->set_hmirror(s, settings.hmirror ? 1 : 0);
}

bool cameraOk() { return s_ok; }
const char* cameraSensorName() { return s_name; }
