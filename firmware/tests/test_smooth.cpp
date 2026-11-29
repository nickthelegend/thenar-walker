#include <cstdio>
#include <cmath>
#include <algorithm>
#include "../libraries/ThenarLink/src/tw_smooth.h"

struct R { float maxv, maxa, maxj, overshoot; int settle; };

// run a move; jerk is measured only while actually moving (the final settle snap is not a real move)
R run(float from, float to, float v, float a, float j, float dt = 0.02f, int n = 600) {
  tw::Smooth s; s.limits(v, a, j); s.reset(from);
  R r{0,0,0,0,-1};
  for (int i = 0; i < n; i++) {
    float pa = s.acc, pp = s.pos;
    float p = s.step(to, dt);
    bool settled = (p == to && s.vel == 0 && s.acc == 0 && pp != to);
    r.maxv = std::max(r.maxv, std::fabs(s.vel));
    r.maxa = std::max(r.maxa, std::fabs(s.acc));
    if (!settled) r.maxj = std::max(r.maxj, std::fabs(s.acc - pa) / dt);
    float over = (to > from) ? p - to : to - p;
    if (over > r.overshoot) r.overshoot = over;
    if (r.settle < 0 && p == to && s.atRest()) r.settle = i;
  }
  return r;
}

void report(const char *name, R r, float v, float a, float j) {
  printf("%-28s settle %5.2fs  v %6.1f/%-6.0f %s  a %6.1f/%-6.0f %s  j %7.1f/%-6.0f %s  overshoot %6.3f %s\n",
         name, r.settle < 0 ? -1.f : r.settle * 0.02f,
         r.maxv, v, r.maxv <= v * 1.01f ? "ok" : "BAD",
         r.maxa, a, r.maxa <= a * 1.01f ? "ok" : "BAD",
         r.maxj, j, r.maxj <= j * 1.02f ? "ok" : "BAD",
         r.overshoot, r.overshoot <= 0.01f ? "none" : (r.overshoot < 4.88f ? "(under PCA step)" : "TOO BIG"));
}

int main() {
  const float V = 300, A = 900, J = 4000;
  printf("calibration limits  v=%.0f us/s  a=%.0f us/s^2  j=%.0f us/s^3\n", V, A, J);
  printf("(PCA9685 quantisation at 50 Hz is 4.88 us, so overshoot below that is invisible)\n\n");
  report("600 us move",      run(1500, 2100, V, A, J), V, A, J);
  report("50 us nudge",      run(1500, 1550, V, A, J), V, A, J);
  report("10 us nudge",      run(1500, 1510, V, A, J), V, A, J);
  report("full 500->2500",   run(500,  2500, V, A, J), V, A, J);
  report("backwards",        run(2100, 1500, V, A, J), V, A, J);
  report("fast limits",      run(1500, 2100, 800, 2500, 12000, 0.02f), 800, 2500, 12000);

  // the realistic case: a live target that moves, like a gamepad stick or a slider
  printf("\nmoving target (gamepad-style): target ramps then reverses\n");
  tw::Smooth s; s.limits(V, A, J); s.reset(1500);
  float maxj = 0, maxa = 0, maxv = 0, prevA = 0, maxErr = 0;
  for (int i = 0; i < 300; i++) {
    float t = (i < 100) ? 1500 + i * 6.0f : (i < 200 ? 2100 - (i - 100) * 6.0f : 1500);
    prevA = s.acc;
    s.step(t, 0.02f);
    maxv = std::max(maxv, std::fabs(s.vel));
    maxa = std::max(maxa, std::fabs(s.acc));
    maxj = std::max(maxj, std::fabs(s.acc - prevA) / 0.02f);
    if (i > 20 && i < 95) maxErr = std::max(maxErr, std::fabs(t - s.pos));
  }
  printf("  peak v %.1f (limit %.0f) %s   peak a %.1f (limit %.0f) %s   peak j %.1f (limit %.0f) %s\n",
         maxv, V, maxv <= V*1.01f ? "ok":"BAD", maxa, A, maxa <= A*1.01f ? "ok":"BAD",
         maxj, J, maxj <= J*1.02f ? "ok":"BAD");
  printf("  lag while tracking a 300 us/s ramp: %.1f us (%.2f deg at 11 us/deg)\n", maxErr, maxErr/11.0f);
  return 0;
}
