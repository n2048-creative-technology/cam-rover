#pragma once
#include "planner.h"
// Sends steering decisions to the car's drive controller over UART (when settings.carOut is on).
void carOutBegin();
void carOutSend(const planner::Decision& d, planner::Mode mode);
uint32_t carOutCount();
