#pragma once
// Steering decisions. Pure C++ (no Arduino) so it can be unit-tested on the PC: see firmware/test/.
// Conventions: steer -1 = full left, +1 = full right. throttle 0..1, forward only (no reverse yet).
// Image coordinates are normalised 0..1, origin top-left; a box bottom (y2) closer to 1 = closer to the car.
#include <cstdint>

namespace planner {

constexpr int kMaxDetections = 24;
constexpr int kPersonClass = 0;   // COCO "person"

enum class Mode : uint8_t { Stop = 0, Manual = 1, Auto = 2 };
const char* modeName(Mode m);
bool parseMode(const char* s, Mode& out);

struct Detection { int cls; float conf; float x1, y1, x2, y2; float dist = 0; };   // dist: metres, 0 = unknown

struct Perception {
  bool valid = false;
  uint32_t rxMs = 0;               // when it arrived (car clock)
  int count = 0;
  Detection det[kMaxDetections];
  float freeL = 0, freeC = 0, freeR = 0;   // free floor ahead per column, 0 (blocked) .. 1 (clear)
  bool hasDepth = false;                    // distances below come from the depth model (fresh)
  float distL = 0, distC = 0, distR = 0;    // nearest obstacle per column, metres
};

struct ManualInput { bool valid = false; uint32_t rxMs = 0; float steer = 0, throttle = 0; };

struct Config {
  float maxThrottle = 0.40f;       // autonomous speed cap
  uint32_t staleMs = 500;          // inputs older than this => stop
  float corridorL = 0.30f, corridorR = 0.70f;   // horizontal band the car will drive through
  float personStopY = 0.60f;       // person box bottom below this line => stop
  float personSlowY = 0.42f;       // ... below this => slow down
  float obstacleNearY = 0.72f;     // other object this close in the corridor => treat centre as blocked
  float freeStop = 0.30f;          // column free-space below this = blocked
  // depth (metres), used instead of the floor-colour estimate when the depth model is running
  float depthStopM = 0.35f;        // obstacle in a column closer than this = blocked
  float depthClearM = 1.50f;       // ... this far or more = fully clear
  float personStopM = 1.00f;       // person in the corridor closer than this => stop
  float personSlowM = 1.80f;       // ... closer than this => slow
  float steerGain = 1.4f;
  float avoidGain = 0.6f;
  float steerRate = 0.15f;         // max steer change per tick (smoothing)
  float throttleRiseRate = 0.05f;  // throttle rises slowly, drops instantly
};

struct Decision {
  float steer = 0, throttle = 0;
  const char* reason = "boot";
};

struct Hazards {
  bool personStop = false;
  float slow = 1.0f;     // throttle multiplier
  float avoid = 0.0f;    // signed steer push away from objects in the corridor
  bool centreBlocked = false;
};

Hazards assess(const Perception& p, const Config& c);
// Clearance per column 0..1: from depth when available, otherwise from the free-space estimate.
void clearance(const Perception& p, const Config& c, float& L, float& C, float& R);

class Planner {
 public:
  explicit Planner(const Config& c = Config()) : cfg_(c) {}
  Decision update(Mode mode, const Perception& p, const ManualInput& m, bool linkUp, uint32_t nowMs);
  const Config& config() const { return cfg_; }
  Config& config() { return cfg_; }
  void reset() { steer_ = 0; throttle_ = 0; }

 private:
  Decision out(float steer, float throttle, const char* reason);
  Decision stop(const char* reason);
  Config cfg_;
  float steer_ = 0, throttle_ = 0;
};

}  // namespace planner
