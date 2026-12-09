#pragma once
#include "planner.h"
// WebSocket link to the PC brain: sends JPEG frames + telemetry, receives perception and commands.
void linkBegin();
void linkLoop();
bool linkUp();

// Shared with the planner task (guarded internally).
void linkSnapshot(planner::Mode& mode, planner::Perception& perc, planner::ManualInput& manual);
void linkPublishDecision(const planner::Decision& d);
void linkForceStop();
