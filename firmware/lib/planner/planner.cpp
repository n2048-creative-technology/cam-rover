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
    bool known = d.dist > 0;
    if (d.cls == kPersonClass) {
      if (prox >= c.personStopY || (known && d.dist < c.personStopM)) h.personStop = true;
      else if (prox >= c.personSlowY || (known && d.dist < c.personSlowM)) h.slow = std::fmin(h.slow, 0.4f);
    } else if (cx > 0.38f && cx < 0.62f && (prox >= c.obstacleNearY || (known && d.dist < c.depthStopM))) {
      h.centreBlocked = true;
    }
    // closeness 0..1: from distance when known, else from the box bottom edge
    float weight = known ? clampf((c.depthClearM - d.dist) / (c.depthClearM - c.depthStopM), 0.f, 1.f)
                         : clampf((prox - 0.3f) / 0.5f, 0.f, 1.f);
    h.avoid += (cx < 0.5f ? 1.f : -1.f) * weight;   // object left of centre => push right
  }
  h.avoid = clampf(h.avoid, -1.f, 1.f);
  return h;
}

void clearance(const Perception& p, const Config& c, float& L, float& C, float& R) {
  if (p.hasDepth) {
    auto score = [&](float m) { return clampf((m - c.depthStopM) / (c.depthClearM - c.depthStopM), 0.f, 1.f); };
    L = score(p.distL); C = score(p.distC); R = score(p.distR);
  } else {
    L = p.freeL; C = p.freeC; R = p.freeR;
  }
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
      float cl, cc, cr;
      clearance(p, cfg_, cl, cc, cr);
      bool blocked = h.centreBlocked || cc < cfg_.freeStop * 0.5f;
      if (blocked && std::fabs(m.steer) < 0.5f) return stop("assist: blocked");
      return out(m.steer, m.throttle * h.slow, h.slow < 1 ? "manual (slowed)" : "manual");
    }
    return out(m.steer, m.throttle, percFresh ? "manual" : "manual (no vision)");
  }

  // Auto
  if (!percFresh) return stop("no perception");
  Hazards h = assess(p, cfg_);
  if (h.personStop) return stop("person ahead");

  float L, C, Rr;
  clearance(p, cfg_, L, C, Rr);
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
