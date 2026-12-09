#include "planner.h"
#include <cmath>
#include <cstring>

namespace planner {

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

const char* modeName(Mode m) {
  switch (m) {
    case Mode::Manual: return "manual";
    case Mode::Auto: return "auto";
    default: return "stop";
  }
}

bool parseMode(const char* s, Mode& out) {
  if (!s) return false;
  if (!strcmp(s, "stop")) { out = Mode::Stop; return true; }
  if (!strcmp(s, "manual")) { out = Mode::Manual; return true; }
  if (!strcmp(s, "auto")) { out = Mode::Auto; return true; }
  return false;
}

Hazards assess(const Perception& p, const Config& c) {
  Hazards h;
  for (int i = 0; i < p.count; ++i) {
    const Detection& d = p.det[i];
    bool inCorridor = d.x2 > c.corridorL && d.x1 < c.corridorR;
    if (!inCorridor) continue;
    float cx = 0.5f * (d.x1 + d.x2);
    float prox = d.y2;   // bottom edge: lower in the image = closer
    if (d.cls == kPersonClass) {
      if (prox >= c.personStopY) h.personStop = true;
      else if (prox >= c.personSlowY) h.slow = std::fmin(h.slow, 0.4f);
    } else if (prox >= c.obstacleNearY && cx > 0.38f && cx < 0.62f) {
      h.centreBlocked = true;
    }
    float weight = clampf((prox - 0.3f) / 0.5f, 0.f, 1.f);
    h.avoid += (cx < 0.5f ? 1.f : -1.f) * weight;   // object left of centre => push right
  }
  h.avoid = clampf(h.avoid, -1.f, 1.f);
  return h;
}

Decision Planner::out(float steerTarget, float throttleTarget, const char* reason) {
  steerTarget = clampf(steerTarget, -1.f, 1.f);
  throttleTarget = clampf(throttleTarget, 0.f, 1.f);
  steer_ += clampf(steerTarget - steer_, -cfg_.steerRate, cfg_.steerRate);
  if (throttleTarget < throttle_) throttle_ = throttleTarget;
  else throttle_ += std::fmin(throttleTarget - throttle_, cfg_.throttleRiseRate);
  Decision d;
  d.steer = steer_;
  d.throttle = throttle_;
  d.reason = reason;
  return d;
}

Decision Planner::stop(const char* reason) {
  throttle_ = 0;
  return out(steer_, 0, reason);   // hold steering, kill throttle immediately
}

Decision Planner::update(Mode mode, const Perception& p, const ManualInput& m, bool linkUp, uint32_t now) {
  if (mode == Mode::Stop) return stop("mode stop");
  if (!linkUp) return stop("link down");

  bool percFresh = p.valid && (now - p.rxMs) <= cfg_.staleMs;

  if (mode == Mode::Manual) {
    if (!m.valid || (now - m.rxMs) > cfg_.staleMs) return stop("no manual input");
    if (percFresh && m.throttle > 0) {
      Hazards h = assess(p, cfg_);
      if (h.personStop) return stop("assist: person ahead");
      bool blocked = h.centreBlocked || p.freeC < cfg_.freeStop * 0.5f;
      if (blocked && std::fabs(m.steer) < 0.5f) return stop("assist: blocked");
      return out(m.steer, m.throttle * h.slow, h.slow < 1 ? "manual (slowed)" : "manual");
    }
    return out(m.steer, m.throttle, percFresh ? "manual" : "manual (no vision)");
  }

  // Auto
  if (!percFresh) return stop("no perception");
  Hazards h = assess(p, cfg_);
  if (h.personStop) return stop("person ahead");

  float L = p.freeL, C = p.freeC, Rr = p.freeR;
  if (h.centreBlocked) C = std::fmin(C, 0.1f);
  float best = std::fmax(L, Rr);
  if (C < cfg_.freeStop && best < cfg_.freeStop) return stop("blocked");

  float steer = cfg_.steerGain * (Rr - L) * (1.f - C) + cfg_.avoidGain * h.avoid;
  const char* reason = "cruise";
  float speed;
  if (C < cfg_.freeStop) {
    // centre blocked, a side is open: turn hard toward it, creep
    float dir = Rr >= L ? 1.f : -1.f;
    steer = dir * std::fmax(std::fabs(steer), 0.8f);
    speed = 0.35f;
    reason = dir > 0 ? "turn right: centre blocked" : "turn left: centre blocked";
  } else {
    speed = clampf((C - cfg_.freeStop) / (1.f - cfg_.freeStop), 0.f, 1.f) * 0.7f + 0.3f;
    if (std::fabs(steer) > 0.25f) reason = steer > 0 ? "veer right" : "veer left";
  }
  if (h.slow < 1.f) reason = "slow: person near";
  return out(steer, cfg_.maxThrottle * speed * h.slow, reason);
}

}  // namespace planner
