#pragma once
#include <Arduino.h>
void netBegin();          // WiFi station, with a setup access point when not connected
void netLoop();
bool netConnected();
String netIp();
bool netApActive();
void httpBegin();         // port 80: status + setup page; port 81: /stream (MJPEG)
