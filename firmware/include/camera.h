#pragma once
#include <esp_camera.h>

bool cameraInit();                 // uses settings; returns false if the sensor is not found
bool cameraOk();
const char* cameraSensorName();
void cameraApplySettings();        // framesize / quality / flips from settings
