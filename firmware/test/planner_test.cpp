// Host unit tests for the steering planner. Run: firmware/test/run.sh
#include "planner.h"
#include <cstdio>
#include <cmath>
using namespace planner;

static int fails = 0;
#define CHECK(cond) do { if (!(cond)) { std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); ++fails; } } while (0)

static Perception room(uint32_t t, float d = 3.0f) {   // depth sectors all at distance d
  Perception p; p.valid = true; p.rxMs = t; p.hasDepth = p.hasSectors = true;
  for (int i = 0; i < kSectors; ++i) p.sector[i] = d;
  p.distL = p.distC = p.distR = d;
  return p;
}
static Detection person(float x1, float x2, float dist, float y2 = 0.6f) { Detection d; d.cls = 0; d.conf = 0.9f; d.x1 = x1; d.x2 = x2; d.y1 = 0.1f; d.y2 = y2; d.dist = dist; return d; }
static Detection object(int cls, float x1, float x2, float dist, bool novel) { Detection d; d.cls = cls; d.conf = 0.8f; d.x1 = x1; d.x2 = x2; d.y1 = 0.4f; d.y2 = 0.7f; d.dist = dist; d.novel = novel; return d; }

// Runs the planner for ms milliseconds at 20 Hz on a fixed perception (re-stamped every tick).
static Decision run(Planner& pl, Mode m, Perception p, uint32_t& t, uint32_t ms, ManualInput mi = ManualInput()) {
  Decision d;
  for (uint32_t end = t + ms; t < end; t += 50) {
    p.rxMs = t;
    mi.rxMs = t;
    d = pl.update(m, p, mi, true, t);
  }
  return d;
}

static Config calm() {   // no random turns / look-arounds during short tests
  Config c; c.curiousMinMs = c.curiousMaxMs = 10000000; c.lookMinMs = c.lookMaxMs = 10000000; c.wanderSigma = 0; return c;
}

int main() {
  ManualInput none;
  // ---- basics
  { Planner pl; uint32_t t = 1000; Decision d = run(pl, Mode::Stop, room(t), t, 1000); CHECK(d.throttle == 0); }
  { Planner pl(calm()); uint32_t t = 1000; Decision d = run(pl, Mode::Auto, room(t), t, 2000);
    CHECK(d.throttle > 0.25f); CHECK(std::fabs(d.steer) < 0.15f); CHECK(d.state == Explore::Cruise); }
  { Planner pl(calm()); uint32_t t = 1000; run(pl, Mode::Auto, room(t), t, 1000);
    Perception p = room(t); Decision d = pl.update(Mode::Auto, p, none, true, t + 800); CHECK(d.throttle == 0); }   // stale
  { Planner pl(calm()); uint32_t t = 1000; run(pl, Mode::Auto, room(t), t, 1000);
    Decision d = pl.update(Mode::Auto, room(t), none, false, t); CHECK(d.throttle == 0); }                     // link down
  { Planner pl(calm()); uint32_t t = 1000; Decision d = run(pl, Mode::Auto, room(t), t, 50); CHECK(d.throttle <= 0.06f); }  // ramp

  // ---- more free space wins, 50 cm rule
  { Planner pl(calm()); uint32_t t = 1000; Perception p = room(t, 1.0f);
    for (int i = 6; i < 9; ++i) p.sector[i] = 3.5f;   // right side open
    Decision d = run(pl, Mode::Auto, p, t, 2000); CHECK(d.steer > 0.4f); CHECK(d.throttle > 0); }
  { Planner pl(calm()); uint32_t t = 1000; Perception p = room(t, 3.0f);
    p.sector[3] = p.sector[4] = p.sector[5] = 0.45f;  // something 45 cm ahead
    Decision d = run(pl, Mode::Auto, p, t, 2000);
    CHECK(std::fabs(d.steer) > 0.5f); CHECK(d.targetX < 0.3f || d.targetX > 0.7f); }
  { Planner pl(calm()); uint32_t t = 1000; Perception p = room(t, 3.0f); p.sector[4] = 0.45f;
    Decision d = run(pl, Mode::Auto, p, t, 2000);
    CHECK(d.targetX < 0.3f || d.targetX > 0.7f); }    // single sector < 50 cm also blocks its neighbours (car width)
  { Planner pl(calm()); uint32_t t = 1000; Perception p = room(t, 0.4f);   // boxed in
    Decision d = run(pl, Mode::Auto, p, t, 1000);
    CHECK(d.throttle == 0); CHECK(d.state == Explore::Escape); CHECK(std::fabs(d.steer) > 0.6f);
    d = run(pl, Mode::Auto, p, t, 4000); CHECK(d.state == Explore::Stuck || d.state == Explore::CuriousTurn || d.state == Explore::Escape); }
  { Planner pl(calm()); uint32_t t = 1000; Perception p = room(t, 0.4f); p.sector[0] = 2.0f; p.sector[1] = 2.0f;
    Decision d = run(pl, Mode::Auto, p, t, 1500); CHECK(d.steer < -0.6f); }   // open on the far left

  // ---- people
  { Planner pl(calm()); uint32_t t = 1000; Perception p = room(t);
    p.count = 2; p.det[0] = person(0.10f, 0.32f, 2.0f); p.det[1] = person(0.62f, 0.85f, 2.2f);
    Decision d = run(pl, Mode::Auto, p, t, 2000);
    CHECK(d.state == Explore::BetweenPeople); CHECK(std::fabs(d.targetX - 0.47f) < 0.12f); CHECK(d.throttle > 0); }
  { Planner pl(calm()); uint32_t t = 1000; Perception p = room(t);   // two groups, aim at the wider gap
    p.count = 4; p.det[0] = person(0.00f, 0.15f, 2.0f); p.det[1] = person(0.14f, 0.25f, 2.0f);
    p.det[2] = person(0.35f, 0.45f, 2.0f); p.det[3] = person(0.75f, 0.95f, 2.0f);
    Decision d = run(pl, Mode::Auto, p, t, 2000);
    CHECK(d.state == Explore::BetweenPeople); CHECK(d.targetX > 0.5f && d.targetX < 0.75f); }
  { Planner pl(calm()); uint32_t t = 1000; Perception p = room(t);
    p.count = 1; p.det[0] = person(0.40f, 0.60f, 0.45f, 0.9f);
    Decision d = run(pl, Mode::Auto, p, t, 1000); CHECK(d.throttle == 0); CHECK(d.state == Explore::WaitPerson); }
  { Planner pl(calm()); uint32_t t = 1000; Perception p = room(t);   // one person ahead at 1.2 m: go around, slowly
    p.count = 1; p.det[0] = person(0.40f, 0.60f, 1.2f);
    Decision d = run(pl, Mode::Auto, p, t, 2000);
    CHECK(d.throttle > 0); CHECK(d.throttle < 0.2f); CHECK(d.targetX < 0.35f || d.targetX > 0.65f); }

  // ---- curiosity
  { Planner pl(calm()); uint32_t t = 1000; Perception p = room(t);
    p.count = 1; p.det[0] = object(56, 0.70f, 0.90f, 2.5f, true);   // novel chair on the right
    Decision d = run(pl, Mode::Auto, p, t, 1500);
    CHECK(d.state == Explore::Investigate); CHECK(d.targetCls == 56); CHECK(d.steer > 0.3f);
    p.det[0].dist = 0.8f;                                            // arrived
    d = run(pl, Mode::Auto, p, t, 200); CHECK(d.state == Explore::Inspect); CHECK(d.throttle == 0);
    d = run(pl, Mode::Auto, p, t, 1600); CHECK(d.state == Explore::CuriousTurn); }   // then wander off
  { Planner pl(calm()); uint32_t t = 1000; Perception p = room(t);
    p.count = 1; p.det[0] = object(56, 0.70f, 0.90f, 2.5f, false);  // already known: ignore
    Decision d = run(pl, Mode::Auto, p, t, 1500); CHECK(d.state == Explore::Cruise); }

  // ---- randomness: over a long run it turns both ways and looks around
  { Config c; Planner pl(c, 12345); uint32_t t = 1000; Perception p = room(t);
    int left = 0, right = 0, looks = 0, curious = 0; Explore prev = Explore::Idle;
    for (int k = 0; k < 20 * 600; ++k, t += 50) {   // 10 minutes
      p.rxMs = t; Decision d = pl.update(Mode::Auto, p, none, true, t);
      if (d.steer < -0.4f) ++left;
      if (d.steer > 0.4f) ++right;
      if (d.state != prev && d.state == Explore::LookAround) ++looks;
      if (d.state != prev && d.state == Explore::CuriousTurn) ++curious;
      prev = d.state;
    }
    CHECK(left > 200); CHECK(right > 200); CHECK(looks >= 5); CHECK(curious >= 15);
    std::printf("10 min explore: left %d right %d ticks, %d look-arounds, %d curious turns\n", left, right, looks, curious); }

  // ---- fallbacks and manual
  { Planner pl(calm()); uint32_t t = 1000; Perception p; p.valid = true; p.freeL = 0.1f; p.freeC = 0.1f; p.freeR = 0.9f;
    Decision d = run(pl, Mode::Auto, p, t, 2000); CHECK(d.steer > 0.4f); }   // floor-colour fallback still steers
  { Planner pl; uint32_t t = 1000; ManualInput mi; mi.valid = true; mi.steer = -0.5f; mi.throttle = 0.6f;
    Decision d = run(pl, Mode::Manual, room(t), t, 2000, mi);
    CHECK(std::fabs(d.steer + 0.5f) < 0.01f); CHECK(std::fabs(d.throttle - 0.6f) < 0.01f); }
  { Planner pl; uint32_t t = 1000; ManualInput mi; mi.valid = true; mi.throttle = 0.6f; Perception p = room(t);
    p.count = 1; p.det[0] = person(0.4f, 0.6f, 0.4f, 0.9f);
    Decision d = run(pl, Mode::Manual, p, t, 1000, mi); CHECK(d.throttle == 0); }
  { Planner pl; uint32_t t = 1000; ManualInput mi; mi.valid = true; mi.throttle = 0.6f; Perception p = room(t);
    p.sector[3] = p.sector[4] = p.sector[5] = 0.4f;
    Decision d = run(pl, Mode::Manual, p, t, 1000, mi); CHECK(d.throttle == 0); }   // assist: wall ahead
  { Planner pl; uint32_t t = 1000; ManualInput mi; mi.valid = true; mi.throttle = 0.6f;
    run(pl, Mode::Manual, room(t), t, 500, mi);
    Decision d = pl.update(Mode::Manual, room(t), mi, true, t + 700); CHECK(d.throttle == 0); }   // joystick silent

  std::printf(fails ? "%d test(s) failed\n" : "all planner tests passed\n", fails);
  return fails ? 1 : 0;
}
