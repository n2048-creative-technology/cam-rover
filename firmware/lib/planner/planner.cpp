#include "planner.h"
#include <cmath>
#include <cstring>

namespace planner {

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
static float sectorX(int i) { return (i + 0.5f) / kSectors; }
static int sectorOf(float x) { int i = (int)(x * kSectors); return i < 0 ? 0 : (i >= kSectors ? kSectors - 1 : i); }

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

const char* exploreName(Explore e) {
  switch (e) {
    case Explore::Cruise: return "cruise";
    case Explore::CuriousTurn: return "curious turn";
    case Explore::LookAround: return "look around";
    case Explore::Investigate: return "investigate";
    case Explore::Inspect: return "inspect";
    case Explore::BetweenPeople: return "between people";
    case Explore::WaitPerson: return "wait for person";
    case Explore::Escape: return "escape";
    case Explore::Stuck: return "stuck";
    default: return "idle";
  }
}

View analyse(const Perception& p, const Config& c) {
  View v;
  // 1. distance per sector: depth sectors > depth thirds > floor-colour estimate
  for (int i = 0; i < kSectors; ++i) {
    int third = i * 3 / kSectors;
    if (p.hasSectors) v.dist[i] = p.sector[i];
    else if (p.hasDepth) v.dist[i] = third == 0 ? p.distL : third == 1 ? p.distC : p.distR;
    else {
      float f = third == 0 ? p.freeL : third == 1 ? p.freeC : p.freeR;
      v.dist[i] = c.stopM + f * (c.clearM - c.stopM);
    }
    v.people[i] = 0;
  }
  // 2. objects and people
  struct Span { float l, r; };
  Span spans[kMaxDetections];
  int ns = 0;
  for (int k = 0; k < p.count; ++k) {
    const Detection& d = p.det[k];
    bool known = d.dist > 0;
    if (d.cls == kPersonClass) {
      if (d.conf < c.personMinConf) continue;
      v.hasPeople = true;
      float l = clampf(d.x1 - c.personMargin, 0, 1), r = clampf(d.x2 + c.personMargin, 0, 1);
      spans[ns++] = {l, r};
      for (int i = sectorOf(l); i <= sectorOf(r); ++i) v.people[i] = 1;
      bool inCorridor = d.x2 > c.corridorL && d.x1 < c.corridorR;
      if (inCorridor && ((known && d.dist < c.personStopM) || d.y2 >= c.personStopY)) v.personStop = true;
      if ((known && d.dist < c.personSlowM) || d.y2 >= c.personSlowY) v.slow = 0.5f;
      if (known)   // a person is an obstacle at their distance too
        for (int i = sectorOf(d.x1); i <= sectorOf(d.x2); ++i) v.dist[i] = std::fmin(v.dist[i], d.dist);
    } else if (!p.hasSectors && !p.hasDepth && d.y2 >= c.obstacleNearY) {
      for (int i = sectorOf(d.x1); i <= sectorOf(d.x2); ++i) v.dist[i] = std::fmin(v.dist[i], c.stopM * 0.9f);
    }
  }
  // 3. clearance, narrowed by neighbours so the gap fits the car
  float raw[kSectors];
  for (int i = 0; i < kSectors; ++i) raw[i] = clampf((v.dist[i] - c.stopM) / (c.clearM - c.stopM), 0, 1);
  for (int i = 0; i < kSectors; ++i) {
    float m = raw[i];
    if (i > 0) m = std::fmin(m, raw[i - 1]);
    if (i < kSectors - 1) m = std::fmin(m, raw[i + 1]);
    v.clear[i] = m;
  }
  // 4. gaps between people / groups (overlapping spans merge into one group)
  for (int a = 1; a < ns; ++a)   // insertion sort by left edge
    for (int b = a; b > 0 && spans[b].l < spans[b - 1].l; --b) { Span t = spans[b]; spans[b] = spans[b - 1]; spans[b - 1] = t; }
  Span groups[kMaxDetections];
  int ng = 0;
  for (int k = 0; k < ns; ++k) {
    if (ng && spans[k].l <= groups[ng - 1].r) groups[ng - 1].r = std::fmax(groups[ng - 1].r, spans[k].r);
    else groups[ng++] = spans[k];
  }
  float bestW = 0;
  for (int g = 0; g + 1 < ng; ++g) {
    float l = groups[g].r, r = groups[g + 1].l, w = r - l, cx = 0.5f * (l + r);
    if (w >= c.minGap && w > bestW && raw[sectorOf(cx)] > 0) { bestW = w; v.hasGap = true; v.gapX = cx; }
  }
  return v;
}

float Planner::rand01() {   // xorshift32
  rng_ ^= rng_ << 13; rng_ ^= rng_ >> 17; rng_ ^= rng_ << 5;
  return (rng_ >> 8) * (1.0f / 16777216.0f);
}

void Planner::enter(Explore s, uint32_t now, uint32_t durMs) {
  state_ = s;
  stateSince_ = now;
  stateUntil_ = now + durMs;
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
  d.state = state_;
  d.targetX = targetX_;
  d.targetCls = state_ == Explore::Investigate || state_ == Explore::Inspect ? targetCls_ : -1;
  return d;
}

Decision Planner::stop(const char* reason) {
  throttle_ = 0;
  return out(steer_, 0, reason);   // hold steering, kill throttle immediately
}

Decision Planner::update(Mode mode, const Perception& p, const ManualInput& m, bool linkUp, uint32_t now) {
  if (mode != Mode::Auto) { state_ = Explore::Idle; timersSet_ = false; }
  if (mode == Mode::Stop) return stop("mode stop");
  if (!linkUp) return stop("link down");
  bool percFresh = p.valid && (now - p.rxMs) <= cfg_.staleMs;

  if (mode == Mode::Manual) {
    if (!m.valid || (now - m.rxMs) > cfg_.staleMs) return stop("no manual input");
    if (percFresh && m.throttle > 0) {
      View v = analyse(p, cfg_);
      if (v.personStop) return stop("assist: person ahead");
      if (v.clear[kSectors / 2] <= 0 && std::fabs(m.steer) < 0.5f) return stop("assist: blocked");
      return out(m.steer, m.throttle * v.slow, v.slow < 1 ? "manual (slowed)" : "manual");
    }
    return out(m.steer, m.throttle, percFresh ? "manual" : "manual (no vision)");
  }

  if (!percFresh) return stop("no perception");
  return explore(p, now);
}

Decision Planner::explore(const Perception& p, uint32_t now) {
  float dt = lastTick_ && now > lastTick_ ? (now - lastTick_) / 1000.f : 0.05f;
  if (dt > 0.5f) dt = 0.5f;
  lastTick_ = now;
  if (!timersSet_) {
    timersSet_ = true;
    nextCurious_ = now + randMs(cfg_.curiousMinMs, cfg_.curiousMaxMs);
    nextLook_ = now + randMs(cfg_.lookMinMs, cfg_.lookMaxMs);
    enter(Explore::Cruise, now);
  }
  View v = analyse(p, cfg_);

  // safety first: someone right in front
  if (v.personStop) { enter(Explore::WaitPerson, now); return stop("waiting: person close ahead"); }
  if (state_ == Explore::WaitPerson) enter(Explore::Cruise, now);

  // timed states
  if (state_ == Explore::Stuck) {
    if (now < stateUntil_) return stop("stuck: pausing");
    turnBias_ = -turnBias_;
    enter(Explore::CuriousTurn, now, randMs(cfg_.curiousTurnMinMs, cfg_.curiousTurnMaxMs));
  }
  if (state_ == Explore::Inspect) {
    if (now < stateUntil_) return stop("inspecting");
    cooldownUntil_ = now + cfg_.investigateCooldownMs;
    turnBias_ = rand01() < 0.5f ? -1.f : 1.f;
    enter(Explore::CuriousTurn, now, randMs(cfg_.curiousTurnMinMs, cfg_.curiousTurnMaxMs));
  }
  if (state_ == Explore::CuriousTurn && now >= stateUntil_) enter(Explore::Cruise, now);
  if (state_ == Explore::LookAround && now >= stateUntil_) enter(Explore::Cruise, now);
  if (state_ == Explore::BetweenPeople && !v.hasGap) enter(Explore::Cruise, now);

  // random new directions
  if (state_ == Explore::Cruise) {
    if (now >= nextLook_) {
      nextLook_ = now + randMs(cfg_.lookMinMs, cfg_.lookMaxMs);
      turnBias_ = rand01() < 0.5f ? -1.f : 1.f;
      enter(Explore::LookAround, now, cfg_.lookDurMs);
    } else if (now >= nextCurious_) {
      nextCurious_ = now + randMs(cfg_.curiousMinMs, cfg_.curiousMaxMs);
      turnBias_ = (rand01() < 0.5f ? -1.f : 1.f) * randRange(0.6f, 1.0f);
      enter(Explore::CuriousTurn, now, randMs(cfg_.curiousTurnMinMs, cfg_.curiousTurnMaxMs));
    }
  }

  // curiosity: go and look at an object the room memory hasn't inspected yet
  const Detection* target = nullptr;
  if ((state_ == Explore::Cruise || state_ == Explore::CuriousTurn) && now >= cooldownUntil_ && !v.hasPeople) {
    float bestArea = 0;
    for (int k = 0; k < p.count; ++k) {
      const Detection& d = p.det[k];
      if (!d.novel || d.cls == kPersonClass || d.conf < cfg_.investigateMinConf) continue;
      float area = (d.x2 - d.x1) * (d.y2 - d.y1);
      if (area > bestArea) { bestArea = area; target = &d; }
    }
    if (target) { targetCls_ = target->cls; enter(Explore::Investigate, now); }
  }
  if (state_ == Explore::Investigate) {
    target = nullptr;
    float bestArea = 0;
    for (int k = 0; k < p.count; ++k) {
      const Detection& d = p.det[k];
      float area = (d.x2 - d.x1) * (d.y2 - d.y1);
      if (d.cls == targetCls_ && area > bestArea) { bestArea = area; target = &d; }
    }
    if (!target || now - stateSince_ > cfg_.investigateTimeoutMs || v.hasPeople) {
      cooldownUntil_ = now + cfg_.investigateCooldownMs;
      enter(Explore::Cruise, now);
    } else if ((target->dist > 0 && target->dist <= cfg_.inspectM) || target->y2 >= 0.88f) {
      targetX_ = 0.5f * (target->x1 + target->x2);
      enter(Explore::Inspect, now, cfg_.inspectMs);
      return stop("inspecting");
    }
  }

  // look around: slow turn on the spot (as tight as the car allows), flip if that side is blocked
  if (state_ == Explore::LookAround) {
    int outer = turnBias_ > 0 ? kSectors - 1 : 0;
    if (v.clear[outer] <= 0 && v.clear[kSectors - 1 - outer] > 0) turnBias_ = -turnBias_;
    outer = turnBias_ > 0 ? kSectors - 1 : 0;
    targetX_ = turnBias_ > 0 ? 1.f : 0.f;
    float thr = v.clear[outer] > 0 ? cfg_.maxThrottle * cfg_.creep : 0.f;
    return out(turnBias_, thr * v.slow, "looking around");
  }

  // where do we want to go?
  float biasX;
  const char* reason;
  if (v.hasGap) {
    biasX = v.gapX;
    reason = "aiming between people";
    if (state_ != Explore::Investigate) enter(Explore::BetweenPeople, now);
  } else if (state_ == Explore::Investigate && target) {
    biasX = 0.5f * (target->x1 + target->x2);
    reason = "investigating";
  } else if (state_ == Explore::CuriousTurn) {
    biasX = 0.5f + 0.5f * turnBias_;
    reason = "curious: new direction";
  } else {
    bias_ += -0.4f * bias_ * dt + cfg_.wanderSigma * std::sqrt(dt) * (rand01() * 2.f - 1.f) * 1.7f;
    bias_ = clampf(bias_, -1.f, 1.f);
    biasX = 0.5f + 0.35f * bias_;
    reason = "exploring";
  }

  // pick the best open sector
  int best = -1;
  float bestScore = -1e9f;
  for (int i = 0; i < kSectors; ++i) {
    if (v.clear[i] <= 0) continue;
    float x = sectorX(i);
    float s = cfg_.wClear * v.clear[i] + cfg_.wBias * (1.f - std::fabs(x - biasX)) - cfg_.wPeople * v.people[i] -
              cfg_.wStraight * std::fabs(x - 0.5f);
    if (s > bestScore) { bestScore = s; best = i; }
  }

  if (best < 0) {   // nowhere to go forward: turn toward the side with more room
    if (state_ != Explore::Escape) {
      float left = 0, right = 0;
      for (int i = 0; i < kSectors / 2; ++i) { left += v.dist[i]; right += v.dist[kSectors - 1 - i]; }
      turnBias_ = right >= left ? 1.f : -1.f;
      enter(Explore::Escape, now);
    }
    if (now - stateSince_ > cfg_.escapeMaxMs) { enter(Explore::Stuck, now, cfg_.stuckMs); return stop("stuck: boxed in"); }
    int outer = turnBias_ > 0 ? kSectors - 1 : 0;
    targetX_ = turnBias_ > 0 ? 1.f : 0.f;
    float thr = v.dist[outer] > cfg_.stopM ? cfg_.maxThrottle * cfg_.creep : 0.f;
    return out(turnBias_, thr * v.slow, turnBias_ > 0 ? "blocked: turning right" : "blocked: turning left");
  }
  if (state_ == Explore::Escape) enter(Explore::Cruise, now);

  float x = sectorX(best);
  targetX_ = x;
  float steer = (x - 0.5f) * 2.f;
  float speed = (0.3f + 0.7f * v.clear[best]) * (1.f - 0.4f * std::fabs(steer)) * v.slow;
  if (state_ == Explore::Investigate && target && target->dist > 0)   // slow down on approach
    speed *= clampf((target->dist - cfg_.inspectM) / 1.0f, 0.3f, 1.f);
  if (v.people[best] > 0) speed *= 0.5f;
  return out(steer, cfg_.maxThrottle * speed, reason);
}

}  // namespace planner
