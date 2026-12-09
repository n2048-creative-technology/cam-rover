#include "link.h"
#include "settings.h"
#include "camera.h"
#include "car_out.h"
#include "net.h"
#include <WebSocketsClient.h>
#include <ArduinoJson.h>
#include <WiFi.h>

using namespace planner;

static WebSocketsClient ws;
static bool s_up = false, s_begun = false;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static Mode s_mode = Mode::Stop;
static Perception s_perc;
static ManualInput s_manual;
static Decision s_decision;

static uint8_t* s_txBuf = nullptr;
static const size_t kTxBufSize = 192 * 1024;
static uint32_t s_frameId = 0, s_lastFrameMs = 0, s_lastTelMs = 0;
static uint32_t s_framesWindow = 0, s_windowStart = 0;
static float s_txFps = 0, s_loopMs = 0, s_frameBytes = 0;
static uint32_t s_percCount = 0;

static void setMode(Mode m) {
  portENTER_CRITICAL(&s_mux);
  s_mode = m;
  portEXIT_CRITICAL(&s_mux);
}

void linkForceStop() { setMode(Mode::Stop); }

static void handlePerception(JsonDocument& doc) {
  Perception p;
  p.valid = true;
  p.rxMs = millis();
  JsonArray dets = doc["d"].as<JsonArray>();
  for (JsonArray d : dets) {
    if (p.count >= kMaxDetections) break;
    Detection& o = p.det[p.count++];
    o.cls = d[0];
    o.conf = d[1].as<float>() / 100.f;
    o.x1 = d[2].as<float>() / 1000.f; o.y1 = d[3].as<float>() / 1000.f;
    o.x2 = d[4].as<float>() / 1000.f; o.y2 = d[5].as<float>() / 1000.f;
    o.dist = d.size() > 6 ? d[6].as<float>() / 100.f : 0.f;   // cm -> m, 0 = unknown
    o.novel = d.size() > 7 && d[7].as<int>() != 0;
  }
  JsonArray sec = doc["sec"].as<JsonArray>();
  if ((int)sec.size() == kSectors && (doc["dage"] | 0) < 1000) {
    p.hasSectors = true;
    for (int i = 0; i < kSectors; ++i) p.sector[i] = sec[i].as<float>() / 100.f;
  }
  JsonArray dist = doc["dist"].as<JsonArray>();
  if (dist.size() == 3 && (doc["dage"] | 0) < 1000) {
    p.hasDepth = true;
    p.distL = dist[0].as<float>() / 100.f; p.distC = dist[1].as<float>() / 100.f; p.distR = dist[2].as<float>() / 100.f;
  }
  JsonArray fr = doc["free"].as<JsonArray>();
  if (fr.size() == 3) {
    p.freeL = fr[0].as<float>() / 1000.f; p.freeC = fr[1].as<float>() / 1000.f; p.freeR = fr[2].as<float>() / 1000.f;
  }
  uint32_t ts = doc["ts"] | 0u;
  if (ts) {
    float lat = (float)(p.rxMs - ts);
    s_loopMs = s_loopMs == 0 ? lat : s_loopMs * 0.8f + lat * 0.2f;
  }
  portENTER_CRITICAL(&s_mux);
  s_perc = p;
  portEXIT_CRITICAL(&s_mux);
  ++s_percCount;
}

static void handleText(const uint8_t* payload, size_t len) {
  JsonDocument doc;
  if (deserializeJson(doc, payload, len)) return;
  const char* t = doc["t"] | "";
  if (!strcmp(t, "perc")) {
    handlePerception(doc);
  } else if (!strcmp(t, "drive")) {
    ManualInput m;
    m.valid = true;
    m.rxMs = millis();
    m.steer = constrain(doc["steer"] | 0.0f, -1.0f, 1.0f);
    m.throttle = constrain(doc["throttle"] | 0.0f, 0.0f, 1.0f);
    portENTER_CRITICAL(&s_mux);
    s_manual = m;
    portEXIT_CRITICAL(&s_mux);
  } else if (!strcmp(t, "mode")) {
    Mode m;
    if (parseMode(doc["mode"] | "", m)) setMode(m);
  } else if (!strcmp(t, "cam")) {
    if (doc["framesize"].is<int>()) settings.framesize = doc["framesize"];
    if (doc["quality"].is<int>()) settings.quality = doc["quality"];
    if (doc["fps"].is<int>()) settings.fps = constrain((int)doc["fps"], 1, 30);
    if (doc["vflip"].is<bool>()) settings.vflip = doc["vflip"];
    if (doc["hmirror"].is<bool>()) settings.hmirror = doc["hmirror"];
    cameraApplySettings();
    settings.save();
  } else if (!strcmp(t, "carout")) {
    settings.carOut = doc["on"] | false;
    settings.save();
    carOutBegin();
  }
}

static void onEvent(WStype_t type, uint8_t* payload, size_t len) {
  switch (type) {
    case WStype_CONNECTED: {
      s_up = true;
      Serial.printf("[link] connected to brain %s:%u\n", settings.brainHost.c_str(), settings.brainPort);
      char hello[192];
      snprintf(hello, sizeof hello, "{\"t\":\"hello\",\"fw\":\"cam-rover 0.3\",\"mac\":\"%s\",\"camera\":\"%s\",\"ip\":\"%s\"}",
               WiFi.macAddress().c_str(), cameraSensorName(), netIp().c_str());
      ws.sendTXT(hello);
      break;
    }
    case WStype_DISCONNECTED:
      if (s_up) Serial.println("[link] brain disconnected");
      s_up = false;
      setMode(Mode::Stop);   // never keep driving without the brain
      break;
    case WStype_TEXT:
      handleText(payload, len);
      break;
    default:
      break;
  }
}

void linkBegin() {
  s_txBuf = (uint8_t*)ps_malloc(kTxBufSize);
  s_windowStart = millis();
}

static void maybeStart() {
  if (s_begun || !netConnected() || !settings.brainHost.length()) return;
  ws.begin(settings.brainHost.c_str(), settings.brainPort, "/ws/car");
  ws.onEvent(onEvent);
  ws.setReconnectInterval(2000);
  ws.enableHeartbeat(3000, 2000, 2);
  s_begun = true;
  Serial.printf("[link] brain at ws://%s:%u/ws/car\n", settings.brainHost.c_str(), settings.brainPort);
}

static void sendFrame() {
  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) return;
  if (s_txBuf && fb->len + 16 <= kTxBufSize) {
    uint32_t id = ++s_frameId, ts = millis();
    uint8_t* h = s_txBuf;
    h[0] = 'R'; h[1] = 'F'; h[2] = 1; h[3] = 0;
    memcpy(h + 4, &id, 4);
    memcpy(h + 8, &ts, 4);
    uint16_t w = fb->width, hh = fb->height;
    memcpy(h + 12, &w, 2);
    memcpy(h + 14, &hh, 2);
    memcpy(h + 16, fb->buf, fb->len);
    s_frameBytes = s_frameBytes * 0.9f + fb->len * 0.1f;
    ws.sendBIN(s_txBuf, fb->len + 16);
    ++s_framesWindow;
  }
  esp_camera_fb_return(fb);
}

static void sendTelemetry() {
  Mode mode;
  Decision d;
  Perception p;
  portENTER_CRITICAL(&s_mux);
  mode = s_mode; d = s_decision; p = s_perc;
  portEXIT_CRITICAL(&s_mux);
  uint32_t now = millis();
  char buf[700];
  snprintf(buf, sizeof buf,
           "{\"t\":\"tel\",\"up\":%lu,\"rssi\":%d,\"heap\":%u,\"psram\":%u,\"temp\":%.1f,"
           "\"tx_fps\":%.1f,\"frame_kb\":%.1f,\"loop_ms\":%.0f,\"perc_age\":%ld,\"depth\":%s,\"mode\":\"%s\","
           "\"steer\":%.3f,\"throttle\":%.3f,\"reason\":\"%s\",\"xs\":\"%s\",\"tx\":%.2f,\"tc\":%d,\"carout\":%s,\"carout_n\":%lu,"
           "\"fsize\":%u,\"quality\":%u,\"fps\":%u,\"vflip\":%s,\"hmirror\":%s}",
           (unsigned long)now, WiFi.RSSI(), (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getFreePsram(), temperatureRead(),
           s_txFps, s_frameBytes / 1024.f, s_loopMs, p.valid ? (long)(now - p.rxMs) : -1L, p.hasDepth ? "true" : "false", modeName(mode),
           d.steer, d.throttle, d.reason, exploreName(d.state), d.targetX, d.targetCls, settings.carOut ? "true" : "false", (unsigned long)carOutCount(),
           settings.framesize, settings.quality, settings.fps, settings.vflip ? "true" : "false",
           settings.hmirror ? "true" : "false");
  ws.sendTXT(buf);
}

void linkLoop() {
  maybeStart();
  if (!s_begun) return;
  ws.loop();
  uint32_t now = millis();
  if (now - s_windowStart >= 1000) {
    s_txFps = s_framesWindow * 1000.f / (now - s_windowStart);
    s_framesWindow = 0;
    s_windowStart = now;
  }
  if (!s_up) return;
  if (cameraOk() && now - s_lastFrameMs >= 1000u / max<uint8_t>(settings.fps, 1)) {
    s_lastFrameMs = now;
    sendFrame();
  }
  if (now - s_lastTelMs >= 200) {
    s_lastTelMs = now;
    sendTelemetry();
  }
}

bool linkUp() { return s_up; }

void linkSnapshot(Mode& mode, Perception& perc, ManualInput& manual) {
  portENTER_CRITICAL(&s_mux);
  mode = s_mode; perc = s_perc; manual = s_manual;
  portEXIT_CRITICAL(&s_mux);
}

void linkPublishDecision(const Decision& d) {
  portENTER_CRITICAL(&s_mux);
  s_decision = d;
  portEXIT_CRITICAL(&s_mux);
}
