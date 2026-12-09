// cam-rover: camera streaming + steering decisions on the ESP32-S3.
#include <Arduino.h>
#include "settings.h"
#include "camera.h"
#include "net.h"
#include "link.h"
#include "car_out.h"
#include "planner.h"

static planner::Planner g_planner;   // seeded from the hardware RNG in setup()

// 20 Hz decision loop, independent of streaming so a slow frame send can't delay a stop.
static void plannerTask(void*) {
  TickType_t last = xTaskGetTickCount();
  for (;;) {
    planner::Mode mode;
    planner::Perception perc;
    planner::ManualInput manual;
    linkSnapshot(mode, perc, manual);
    planner::Decision d = g_planner.update(mode, perc, manual, linkUp(), millis());
    linkPublishDecision(d);
    carOutSend(d, mode);
    vTaskDelayUntil(&last, pdMS_TO_TICKS(50));
  }
}

static void printStatus() {
  Serial.printf("chip %s rev %d, %u MHz, flash %u MB, PSRAM %u KB (free %u KB), heap free %u KB\n",
                ESP.getChipModel(), ESP.getChipRevision(), ESP.getCpuFreqMHz(), ESP.getFlashChipSize() >> 20,
                ESP.getPsramSize() >> 10, ESP.getFreePsram() >> 10, ESP.getFreeHeap() >> 10);
  Serial.printf("camera %s | wifi '%s' %s ip %s | AP %s | brain %s:%u link %s | car out %s\n",
                cameraSensorName(), settings.ssid.c_str(), netConnected() ? "up" : "down", netIp().c_str(),
                netApActive() ? "on" : "off", settings.brainHost.c_str(), settings.brainPort, linkUp() ? "up" : "down",
                settings.carOut ? "on" : "off");
}

// Serial console: wifi "<ssid>" <password> | brain <host> [port] | carout on|off | status | reboot | forget
static void handleCommand(String line) {
  line.trim();
  if (!line.length()) return;
  int sp = line.indexOf(' ');
  String cmd = sp < 0 ? line : line.substring(0, sp);
  String rest = sp < 0 ? "" : line.substring(sp + 1);
  rest.trim();
  if (cmd == "wifi") {
    String ssid, pass;
    if (rest.startsWith("\"")) {
      int q = rest.indexOf('"', 1);
      if (q < 0) { Serial.println("missing closing quote"); return; }
      ssid = rest.substring(1, q);
      pass = rest.substring(q + 1);
    } else {
      int s = rest.indexOf(' ');
      ssid = s < 0 ? rest : rest.substring(0, s);
      pass = s < 0 ? "" : rest.substring(s + 1);
    }
    pass.trim();
    settings.ssid = ssid;
    settings.pass = pass;
    settings.save();
    Serial.printf("saved WiFi '%s', rebooting\n", ssid.c_str());
    delay(300);
    ESP.restart();
  } else if (cmd == "brain") {
    int s = rest.indexOf(' ');
    settings.brainHost = s < 0 ? rest : rest.substring(0, s);
    if (s > 0) settings.brainPort = rest.substring(s + 1).toInt();
    settings.save();
    Serial.printf("saved brain %s:%u, rebooting\n", settings.brainHost.c_str(), settings.brainPort);
    delay(300);
    ESP.restart();
  } else if (cmd == "carout") {
    settings.carOut = rest == "on";
    settings.save();
    carOutBegin();
    Serial.printf("car output %s\n", settings.carOut ? "on" : "off");
  } else if (cmd == "status") {
    printStatus();
  } else if (cmd == "reboot") {
    ESP.restart();
  } else if (cmd == "forget") {
    settings = Settings();
    settings.save();
    Serial.println("settings cleared, rebooting");
    delay(300);
    ESP.restart();
  } else {
    Serial.println("commands: wifi \"<ssid>\" <password> | brain <host> [port] | carout on|off | status | reboot | forget");
  }
}

static void pollConsole() {
  static String buf;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') { handleCommand(buf); buf = ""; }
    else if (buf.length() < 200) buf += c;
  }
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\n=== cam-rover 0.3 ===");
  settings.load();
  if (!psramFound()) Serial.println("[boot] WARNING: no PSRAM found");
  if (!cameraInit()) Serial.println("[boot] camera not available, continuing without it");
  netBegin();
  httpBegin();
  linkBegin();
  carOutBegin();
  g_planner.seed(esp_random());
  xTaskCreatePinnedToCore(plannerTask, "planner", 4096, nullptr, 3, nullptr, 0);
  printStatus();
}

void loop() {
  pollConsole();
  netLoop();
  linkLoop();
  static uint32_t lastStatus = 0;
  if (millis() - lastStatus > 30000) { lastStatus = millis(); printStatus(); }
  delay(1);
}
