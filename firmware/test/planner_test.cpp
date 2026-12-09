// Host unit tests for the steering planner. Run: firmware/test/run.sh
#include "planner.h"
#include <cstdio>
#include <cmath>
using namespace planner;

static int fails = 0;
#define CHECK(cond) do { if (!(cond)) { std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); ++fails; } } while (0)

static Perception clearView(uint32_t t) {
  Perception p; p.valid = true; p.rxMs = t; p.freeL = p.freeC = p.freeR = 0.9f; return p;
}
static Decision run(Planner& pl, Mode m, const Perception& p, const ManualInput& mi, uint32_t t, int ticks = 40) {
  Decision d;
  for (int i = 0; i < ticks; ++i) d = pl.update(m, p, mi, true, t);
  return d;
}

int main() {
  ManualInput none;
  { Planner pl; Decision d = run(pl, Mode::Stop, clearView(1000), none, 1000);
    CHECK(d.throttle == 0); }
  { Planner pl; Decision d = run(pl, Mode::Auto, clearView(1000), none, 1000);
    CHECK(d.throttle > 0.3f); CHECK(std::fabs(d.steer) < 0.05f); }
  { Planner pl; run(pl, Mode::Auto, clearView(1000), none, 1000);
    Decision d = pl.update(Mode::Auto, clearView(1000), none, true, 1000 + 800);
    CHECK(d.throttle == 0); }   // stale perception
  { Planner pl; run(pl, Mode::Auto, clearView(1000), none, 1000);
    Decision d = pl.update(Mode::Auto, clearView(1000), none, false, 1000);
    CHECK(d.throttle == 0); }   // link down
  { Planner pl; Perception p = clearView(1000);
    p.count = 1; p.det[0] = {kPersonClass, 0.9f, 0.4f, 0.2f, 0.6f, 0.8f};
    Decision d = run(pl, Mode::Auto, p, none, 1000);
    CHECK(d.throttle == 0); }   // person close in path
  { Planner pl; Perception p = clearView(1000);
    p.count = 1; p.det[0] = {kPersonClass, 0.9f, 0.05f, 0.2f, 0.2f, 0.9f};
    Decision d = run(pl, Mode::Auto, p, none, 1000);
    CHECK(d.throttle > 0.2f); } // person off to the side: keep going
  { Planner pl; Perception p = clearView(1000); p.freeC = 0.1f; p.freeL = 0.1f; p.freeR = 0.8f;
    Decision d = run(pl, Mode::Auto, p, none, 1000);
    CHECK(d.steer > 0.7f); CHECK(d.throttle > 0); }   // turn toward open right side
  { Planner pl; Perception p = clearView(1000); p.freeC = 0.8f; p.freeL = 0.9f; p.freeR = 0.3f;
    Decision d = run(pl, Mode::Auto, p, none, 1000);
    CHECK(d.steer < 0); }       // veer away from the closer right side
  { Planner pl; Perception p = clearView(1000); p.freeL = p.freeC = p.freeR = 0.1f;
    Decision d = run(pl, Mode::Auto, p, none, 1000);
    CHECK(d.throttle == 0); }   // boxed in
  { Planner pl; Perception p = clearView(1000);
    p.count = 1; p.det[0] = {56, 0.8f, 0.35f, 0.4f, 0.55f, 0.85f};   // chair, left of centre, close
    Decision d = run(pl, Mode::Auto, p, none, 1000);
    CHECK(d.steer > 0.3f); }    // steer away from it
  { Planner pl; ManualInput mi; mi.valid = true; mi.rxMs = 1000; mi.steer = -0.5f; mi.throttle = 0.6f;
    Decision d = run(pl, Mode::Manual, clearView(1000), mi, 1000);
    CHECK(std::fabs(d.steer + 0.5f) < 0.01f); CHECK(std::fabs(d.throttle - 0.6f) < 0.01f); }
  { Planner pl; ManualInput mi; mi.valid = true; mi.rxMs = 1000; mi.throttle = 0.6f;
    Perception p = clearView(1000); p.count = 1; p.det[0] = {kPersonClass, 0.9f, 0.4f, 0.2f, 0.6f, 0.8f};
    Decision d = run(pl, Mode::Manual, p, mi, 1000);
    CHECK(d.throttle == 0); }   // manual assist stops for a person
  { Planner pl; ManualInput mi; mi.valid = true; mi.rxMs = 1000; mi.throttle = 0.6f;
    Decision d = run(pl, Mode::Manual, clearView(1000), mi, 1000);
    d = pl.update(Mode::Manual, clearView(1000), mi, true, 1700);
    CHECK(d.throttle == 0); }   // joystick went silent
  { Planner pl; Decision d = run(pl, Mode::Auto, clearView(1000), none, 1000, 1);
    CHECK(d.throttle <= 0.06f); } // throttle ramps up, no jump start
  std::printf(fails ? "%d test(s) failed\n" : "all planner tests passed\n", fails);
  return fails ? 1 : 0;
}
