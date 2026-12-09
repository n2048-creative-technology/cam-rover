#pragma once
// Steering decisions. Pure C++ (no Arduino) so it can be unit-tested on the PC: see firmware/test/.
// Conventions: steer -1 = full left, +1 = full right. throttle 0..1, forward only.
// Image coordinates are normalised 0..1, origin top-left; a box bottom (y2) closer to 1 = closer to the car.
//
// Auto mode is an explorer (see docs/ARCHITECTURE.md):
//  - the view is split into kSectors directions, each with the nearest obstacle distance (depth model)
//  - it never steers into a sector (or its neighbours, for the car's width) closer than stopM (0.5 m)
//  - with people in view it aims through the widest gap between people / groups
//  - otherwise it follows a slowly drifting random bias, makes random "curious" turns, looks around now and then,
//    and goes to inspect objects the brain marks as novel; over time this covers the room (random-bounce coverage)
#include <cstdint>

namespace planner {

constexpr int kMaxDetections = 24;
constexpr int kSectors = 9;
constexpr int kPersonClass = 0;   // COCO "person"

enum class Mode : uint8_t { Stop = 0, Manual = 1, Auto = 2 };
enum class Explore : uint8_t { Idle = 0, Cruise, CuriousTurn, LookAround, Investigate, Inspect, BetweenPeople,
                               WaitPerson, Escape, Stuck };
const char* modeName(Mode m);
bool parseMode(const char* s, Mode& out);
const char* exploreName(Explore e);

struct Detection {
  int cls = 0;
  float conf = 0, x1 = 0, y1 = 0, x2 = 0, y2 = 0;
  float dist = 0;      // metres, 0 = unknown
  bool novel = false;  // brain's room memory has not inspected this object yet
};

struct Perception {
  bool valid = false;
  uint32_t rxMs = 0;                       // when it arrived (car clock)
  int count = 0;
  Detection det[kMaxDetections];
  float freeL = 0, freeC = 0, freeR = 0;   // floor-colour free space per third, 0..1 (fallback)
  bool hasDepth = false;
  float distL = 0, distC = 0, distR = 0;   // nearest obstacle per third, metres
  bool hasSectors = false;
  float sector[kSectors] = {};             // nearest obstacle per sector (left to right), metres
};

struct ManualInput { bool valid = false; uint32_t rxMs = 0; float steer = 0, throttle = 0; };

struct Config {
  float maxThrottle = 0.40f;       // autonomous speed cap
  uint32_t staleMs = 500;          // inputs older than this => stop
  float corridorL = 0.30f, corridorR = 0.70f;   // horizontal band the car drives through
  float stopM = 0.50f;             // never drive toward anything closer than this
  float clearM = 2.00f;            // this far or more = fully clear
  float obstacleNearY = 0.72f;     // without depth: non-person box bottom below this = blocks its sectors
  // people
  float personMinConf = 0.40f;
  float personStopM = 0.50f, personStopY = 0.82f;   // person this close in the path => wait
  float personSlowM = 1.50f, personSlowY = 0.55f;   // => half speed
  float personMargin = 0.03f;      // widen person boxes by this (image fraction) on each side
  float minGap = 0.12f;            // narrowest gap between people worth aiming for (image fraction)
  // sector scoring
  float wClear = 1.0f, wBias = 0.7f, wPeople = 1.5f, wStraight = 0.15f;
  // output smoothing
  float steerRate = 0.15f;         // max steer change per tick
  float throttleRiseRate = 0.05f;  // throttle rises slowly, drops instantly
  float creep = 0.35f;             // fraction of maxThrottle while turning hard / looking around
  // exploration timing (ms)
  uint32_t curiousMinMs = 6000, curiousMaxMs = 20000;   // time between random new directions
  uint32_t curiousTurnMinMs = 1000, curiousTurnMaxMs = 3000;
  uint32_t lookMinMs = 45000, lookMaxMs = 90000;        // time between look-arounds
  uint32_t lookDurMs = 4000;
  uint32_t investigateTimeoutMs = 15000, investigateCooldownMs = 20000, inspectMs = 1500;
  float inspectM = 0.90f;          // stop this far from an object being inspected
  float investigateMinConf = 0.45f;
  uint32_t escapeMaxMs = 4000, stuckMs = 1500;
  float wanderSigma = 0.6f;        // random-walk strength of the wander bias (per sqrt(second))
};

struct Decision {
  float steer = 0, throttle = 0;
  const char* reason = "boot";
  Explore state = Explore::Idle;
  float targetX = 0.5f;   // where it is heading, image x 0..1
  int targetCls = -1;     // class being investigated, -1 none
};

// What the planner makes of one perception message.
struct View {
  float dist[kSectors];    // metres
  float clear[kSectors];   // 0..1, already narrowed by the neighbours (car width)
  float people[kSectors];  // 1 where a person (with margin) covers the sector
  bool hasPeople = false;
  bool hasGap = false;
  float gapX = 0.5f;       // centre of the widest gap between people
  bool personStop = false; // a person is too close in the driving corridor
  float slow = 1.0f;       // speed multiplier near people
};
View analyse(const Perception& p, const Config& c);

class Planner {
 public:
  explicit Planner(const Config& c = Config(), uint32_t seed = 0x9E3779B9u) : cfg_(c), rng_(seed ? seed : 1) {}
  Decision update(Mode mode, const Perception& p, const ManualInput& m, bool linkUp, uint32_t nowMs);
  const Config& config() const { return cfg_; }
  Config& config() { return cfg_; }
  Explore state() const { return state_; }
  void seed(uint32_t s) { rng_ = s ? s : 1; }

 private:
  Decision explore(const Perception& p, uint32_t now);
  Decision out(float steer, float throttle, const char* reason);
  Decision stop(const char* reason);
  float rand01();
  float randRange(float a, float b) { return a + (b - a) * rand01(); }
  uint32_t randMs(uint32_t a, uint32_t b) { return a + (uint32_t)((b - a) * rand01()); }
  void enter(Explore s, uint32_t now, uint32_t durMs = 0);

  Config cfg_;
  uint32_t rng_;
  float steer_ = 0, throttle_ = 0;
  Explore state_ = Explore::Idle;
  bool timersSet_ = false;
  uint32_t lastTick_ = 0, stateSince_ = 0, stateUntil_ = 0, nextCurious_ = 0, nextLook_ = 0, cooldownUntil_ = 0;
  float bias_ = 0, turnBias_ = 0, targetX_ = 0.5f;
  int targetCls_ = -1;
};

}  // namespace planner
