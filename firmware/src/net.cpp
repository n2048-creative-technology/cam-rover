#include "net.h"
#include "settings.h"
#include "camera.h"
#include <WiFi.h>
#include <esp_http_server.h>

static bool s_ap = false;
static uint32_t s_lostSince = 0;
static String s_apName;

static void startAp() {
  if (s_ap) return;
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(s_apName.c_str(), "camrover123");
  s_ap = true;
  Serial.printf("[net] setup AP '%s' (password camrover123) at http://%s/\n", s_apName.c_str(),
                WiFi.softAPIP().toString().c_str());
}

static void stopAp() {
  if (!s_ap) return;
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_STA);
  s_ap = false;
  Serial.println("[net] setup AP off");
}

void netBegin() {
  uint8_t mac[6];
  WiFi.macAddress(mac);
  char name[24];
  snprintf(name, sizeof name, "CamRover-%02X%02X", mac[4], mac[5]);
  s_apName = name;
  WiFi.setHostname("cam-rover");
  WiFi.setSleep(false);   // lower latency for streaming
  WiFi.mode(WIFI_STA);
  if (settings.ssid.length()) {
    Serial.printf("[net] connecting to '%s'\n", settings.ssid.c_str());
    WiFi.begin(settings.ssid.c_str(), settings.pass.c_str());
  } else {
    Serial.println("[net] no WiFi configured");
    startAp();
  }
  s_lostSince = millis();
}

void netLoop() {
  static bool wasUp = false;
  bool up = WiFi.status() == WL_CONNECTED;
  if (up && !wasUp) {
    Serial.printf("[net] connected, IP %s, RSSI %d\n", WiFi.localIP().toString().c_str(), WiFi.RSSI());
    stopAp();
  }
  if (!up && wasUp) s_lostSince = millis();
  wasUp = up;
  if (!up && !s_ap && millis() - s_lostSince > 20000) startAp();   // give up waiting: offer setup
  // keep trying the saved network (the driver does not always retry after a failed first attempt)
  static uint32_t lastRetry = 0;
  if (!up && settings.ssid.length() && millis() - lastRetry > 10000) {
    lastRetry = millis();
    Serial.printf("[net] WiFi '%s' not connected (status %d), retrying\n", settings.ssid.c_str(), (int)WiFi.status());
    WiFi.disconnect(false, false);
    WiFi.begin(settings.ssid.c_str(), settings.pass.c_str());
  }
}

bool netConnected() { return WiFi.status() == WL_CONNECTED; }
String netIp() { return WiFi.localIP().toString(); }
bool netApActive() { return s_ap; }

// ---------------------------------------------------------------- HTTP
static const char kPage[] = R"HTML(<!doctype html><html><head><meta name=viewport content="width=device-width">
<title>cam-rover</title><style>body{font-family:sans-serif;background:#111;color:#ddd;margin:1em}
input{margin:.2em 0;padding:.3em;width:16em}img{max-width:100%;background:#000}a{color:#8cf}</style></head><body>
<h2>cam-rover</h2><p id=st>loading…</p><img id=v>
<h3>Setup</h3><form method=post action=/setup>
WiFi SSID<br><input name=ssid><br>WiFi password<br><input name=pass type=password><br>
Brain host (PC IP)<br><input name=bhost><br>Brain port<br><input name=bport value=8765><br>
<button>Save &amp; reboot</button></form><p>Empty fields keep their current value.</p>
<script>fetch('/status').then(r=>r.json()).then(s=>{st.textContent=JSON.stringify(s);});
v.src=location.protocol+'//'+location.hostname+':81/stream';</script></body></html>)HTML";

static esp_err_t pageHandler(httpd_req_t* req) {
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, kPage, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t statusHandler(httpd_req_t* req) {
  char buf[384];
  snprintf(buf, sizeof buf,
           "{\"ip\":\"%s\",\"ssid\":\"%s\",\"rssi\":%d,\"ap\":%s,\"brain\":\"%s:%u\",\"camera\":\"%s\","
           "\"heap\":%u,\"psram\":%u,\"uptime_s\":%lu}",
           netIp().c_str(), settings.ssid.c_str(), WiFi.RSSI(), s_ap ? "true" : "false",
           settings.brainHost.c_str(), settings.brainPort, cameraSensorName(),
           (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getFreePsram(), (unsigned long)(millis() / 1000));
  httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, buf, HTTPD_RESP_USE_STRLEN);
}

static String urlDecode(const String& s) {
  String o;
  for (size_t i = 0; i < s.length(); ++i) {
    char c = s[i];
    if (c == '+') o += ' ';
    else if (c == '%' && i + 2 < s.length()) {
      char hex[3] = {s[i + 1], s[i + 2], 0};
      o += (char)strtol(hex, nullptr, 16);
      i += 2;
    } else o += c;
  }
  return o;
}

static String formField(const String& body, const char* key) {
  String k = String(key) + "=";
  int start = 0;
  while (start < (int)body.length()) {
    int end = body.indexOf('&', start);
    if (end < 0) end = body.length();
    if (body.substring(start, start + k.length()) == k) return urlDecode(body.substring(start + k.length(), end));
    start = end + 1;
  }
  return "";
}

static esp_err_t setupHandler(httpd_req_t* req) {
  if (req->content_len > 1024) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "too long");
  char buf[1025];
  int got = 0;
  while (got < (int)req->content_len) {
    int r = httpd_req_recv(req, buf + got, req->content_len - got);
    if (r <= 0) return ESP_FAIL;
    got += r;
  }
  buf[got] = 0;
  String body(buf);
  String v;
  if ((v = formField(body, "ssid")).length()) settings.ssid = v;
  if ((v = formField(body, "pass")).length()) settings.pass = v;
  if ((v = formField(body, "bhost")).length()) settings.brainHost = v;
  if ((v = formField(body, "bport")).length()) settings.brainPort = v.toInt();
  settings.save();
  httpd_resp_sendstr(req, "Saved. Rebooting…");
  delay(500);
  ESP.restart();
  return ESP_OK;
}

#define PART_BOUNDARY "rvrframe"
static esp_err_t streamHandler(httpd_req_t* req) {
  httpd_resp_set_type(req, "multipart/x-mixed-replace;boundary=" PART_BOUNDARY);
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  char hdr[96];
  while (true) {
    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) { delay(10); continue; }
    int n = snprintf(hdr, sizeof hdr, "\r\n--" PART_BOUNDARY "\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",
                     (unsigned)fb->len);
    esp_err_t r = httpd_resp_send_chunk(req, hdr, n);
    if (r == ESP_OK) r = httpd_resp_send_chunk(req, (const char*)fb->buf, fb->len);
    esp_camera_fb_return(fb);
    if (r != ESP_OK) break;
  }
  return ESP_OK;
}

void httpBegin() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.server_port = 80;
  cfg.ctrl_port = 32768;
  httpd_handle_t main = nullptr;
  if (httpd_start(&main, &cfg) == ESP_OK) {
    httpd_uri_t page = {"/", HTTP_GET, pageHandler, nullptr};
    httpd_uri_t status = {"/status", HTTP_GET, statusHandler, nullptr};
    httpd_uri_t setup = {"/setup", HTTP_POST, setupHandler, nullptr};
    httpd_register_uri_handler(main, &page);
    httpd_register_uri_handler(main, &status);
    httpd_register_uri_handler(main, &setup);
  }
  cfg.server_port = 81;
  cfg.ctrl_port = 32769;
  httpd_handle_t stream = nullptr;
  if (httpd_start(&stream, &cfg) == ESP_OK) {
    httpd_uri_t s = {"/stream", HTTP_GET, streamHandler, nullptr};
    httpd_register_uri_handler(stream, &s);
  }
}
