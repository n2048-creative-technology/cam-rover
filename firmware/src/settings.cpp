#include "settings.h"
#include <Preferences.h>

Settings settings;

void Settings::load() {
  Preferences p;
  p.begin("rover", true);
  ssid = p.getString("ssid", "");
  pass = p.getString("pass", "");
  brainHost = p.getString("bhost", "");
  brainPort = p.getUShort("bport", 8765);
  framesize = p.getUChar("fsize", 5);
  quality = p.getUChar("qual", 12);
  fps = p.getUChar("fps", 15);
  vflip = p.getBool("vflip", false);
  hmirror = p.getBool("hmir", false);
  carOut = p.getBool("carout", false);
  p.end();
}

void Settings::save() const {
  Preferences p;
  p.begin("rover", false);
  p.putString("ssid", ssid);
  p.putString("pass", pass);
  p.putString("bhost", brainHost);
  p.putUShort("bport", brainPort);
  p.putUChar("fsize", framesize);
  p.putUChar("qual", quality);
  p.putUChar("fps", fps);
  p.putBool("vflip", vflip);
  p.putBool("hmir", hmirror);
  p.putBool("carout", carOut);
  p.end();
}
