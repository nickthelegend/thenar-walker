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
  // This is the OLD way of driving a joint from a stick -- move a target, let step() chase it. It is
  // kept because the lag it reports is the whole reason stepVel() exists; see "velocity mode" below.
  printf("\nmoving target (chase a stick-moved target -- superseded by velocity mode)\n");
  tw::Smooth s; s.limits(V, A, J); s.reset(1500);
  float maxj = 0, maxa = 0, maxv = 0, prevA = 0, maxErr = 0;
  for (int i = 0; i < 300; i++) {
    float t = (i < 100) ? 1500 + i * 6.0f : (i < 200 ? 2100 - (i - 100) * 6.0f : 1500);
    prevA = s.acc;
    float pp = s.pos;
    s.step(t, 0.02f);
    const bool settled = (s.pos == t && s.vel == 0 && s.acc == 0 && pp != t);
    maxv = std::max(maxv, std::fabs(s.vel));
    maxa = std::max(maxa, std::fabs(s.acc));
    if (!settled) maxj = std::max(maxj, std::fabs(s.acc - prevA) / 0.02f);   // the arrival snap is not a move
    if (i > 20 && i < 95) maxErr = std::max(maxErr, std::fabs(t - s.pos));
  }
  printf("  peak v %.1f (limit %.0f) %s   peak a %.1f (limit %.0f) %s   peak j %.1f (limit %.0f) %s\n",
         maxv, V, maxv <= V*1.01f ? "ok":"BAD", maxa, A, maxa <= A*1.01f ? "ok":"BAD",
         maxj, J, maxj <= J*1.02f ? "ok":"BAD");
  printf("  lag while tracking a 300 us/s ramp: %.1f us (%.2f deg at 11 us/deg)\n", maxErr, maxErr/11.0f);

  // ----------------------------------------------------------------- chatter at rest
  // The buzz you hear from a digital servo that has "arrived" is the controller flipping its desired
  // acceleration sign every frame. Count sign reversals over a long hold: it must be zero.
  printf("\nchatter at rest (acceleration sign reversals while holding a fixed target)\n");
  for (float lag : {0.0f, 0.04f}) {
    tw::Smooth h; h.limits(V, A, J); h.alag = lag; h.reset(1500);
    for (int i = 0; i < 100; i++) h.step(1700, 0.02f);     // get there first
    int rev = 0, moved = 0; float last = 0, amp = 0;
    for (int i = 0; i < 400; i++) {
      h.step(1700, 0.02f);
      if (h.acc * last < 0) rev++;
      if (h.acc != 0) last = h.acc;
      if (h.vel != 0) moved++;
      amp = std::max(amp, std::fabs(h.pos - 1700));
    }
    printf("  alag %.2fs -> %3d reversals, %3d/400 ticks moving, wobble %.4f us   %s\n", lag, rev, moved, amp,
           rev == 0 ? "quiet" : "BUZZES");
  }

  // ----------------------------------------------------------------- stick conditioning
  printf("\nstick conditioning (deadzone 0.12, expo 0.55, tau 0.07s; axis full scale 512)\n");
  tw::Stick st;
  printf("  shape:  centre %.3f   +6 counts %.3f   half %.3f   full %.3f   full- %.3f\n",
         st.shape(0, 512), st.shape(6, 512), st.shape(256, 512), st.shape(512, 512), st.shape(-512, 512));
  if (st.shape(6, 512) != 0) printf("  BAD: resting jitter leaks through the deadzone\n");
  if (std::fabs(st.shape(512, 512) - 1.0f) > 1e-5f) printf("  BAD: full travel does not reach 1.0\n");
  // a 4-count staircase, as a real pad reports a slow stick movement
  float prev = 0, maxJump = 0;
  for (int i = 0; i < 120; i++) {
    float raw = (float)((i / 2) * 4);                     // steps of 4 counts, every other tick
    if (raw > 512) raw = 512;
    float o = st.step(raw, 512, 0.02f);
    maxJump = std::max(maxJump, std::fabs(o - prev));
    prev = o;
  }
  printf("  staircase input -> biggest single-tick output jump %.4f (%.1f%% of full travel)  %s\n",
         maxJump, maxJump * 100, maxJump < 0.05f ? "smooth" : "STEPPY");
  st.reset();
  int n0 = 0;
  for (int i = 0; i < 40; i++) if (st.step(0, 512, 0.02f) == 0) n0++;
  printf("  released stick reaches exact zero: %s\n", n0 == 40 ? "yes" : "NO -- it would creep");

  // ----------------------------------------------------------------- velocity mode (the gamepad path)
  // What matters here is NOT settling time, it is (a) that the joint runs at the speed asked for with
  // no standing lag, (b) that start and stop are still jerk-limited, and (c) that it eases into its
  // end stops rather than slamming into them.
  printf("\nvelocity mode: stick full over for 1s, released, then full over the other way\n");
  {
    tw::Smooth s2; s2.limits(V, A, J); s2.reset(1500);
    float mj = 0, ma = 0, mv = 0, pA = 0, steady = 0;
    int t_reach = -1;
    for (int i = 0; i < 200; i++) {
      float vc = (i < 50) ? V : (i < 75 ? 0.0f : (i < 125 ? -V : 0.0f));
      pA = s2.acc;
      s2.stepVel(vc, 0.02f, 500, 2500);
      mv = std::max(mv, std::fabs(s2.vel));
      ma = std::max(ma, std::fabs(s2.acc));
      mj = std::max(mj, std::fabs(s2.acc - pA) / 0.02f);
      if (i >= 40 && i < 50) steady = std::fabs(s2.vel);          // speed late in the hold
      if (t_reach < 0 && i < 50 && std::fabs(s2.vel) >= V * 0.99f) t_reach = i;
    }
    printf("  peak v %.1f/%-4.0f %s   peak a %.1f/%-4.0f %s   peak j %.1f/%-5.0f %s\n",
           mv, V, mv <= V * 1.01f ? "ok" : "BAD", ma, A, ma <= A * 1.01f ? "ok" : "BAD",
           mj, J, mj <= J * 1.02f ? "ok" : "BAD");
    printf("  standing lag: holds %.1f us/s of the %.0f us/s commanded -> %s\n", steady, V,
           steady >= V * 0.999f ? "none (exact)" : "SLOW");
    printf("  reaches full speed in %.2fs of S-curve ramp (that ramp IS the smoothness)\n", t_reach * 0.02f);
  }
  // THE CASE THAT WAS MISSED. Releasing the stick in mid-air, through the real input path (tw::Stick
  // filter -> stepVel -> 12-bit PCA count). The first stepVel() passed every check above and still
  // swung +-15 us at ~1.1 Hz forever after release, because nothing here looked at the stop itself.
  // A joint at rest must not rock. Judged on what the SERVO receives -- the 12-bit PCA9685 count, 4.88 us
  // a step -- because a float wobble smaller than one count never reaches the servo at all. Also run
  // with joints started near the end stop, so a release while braking into a limit is covered.
  printf("\nvelocity mode: stick released in mid-air (all joints x presets x hold times x deflections x start)\n");
  {
    const float lim[6][3] = {{480,1300,6000},{400,1000,4500},{480,1300,6000},{600,1800,9000},{700,2200,11000},{500,1500,7000}};
    const float pre[3] = {0.45f, 1.0f, 1.7f};
    const float holds[4] = {0.1f, 0.4f, 1.0f, 2.0f}, defls[2] = {0.3f, 1.0f}, starts[2] = {1500, 2300};
    int bad = 0, cases = 0, settleTicks = 0; float worstTail = 0, worstJ = 0, worstArrive = 0, worstSnapStep = 0;
    for (int p = 0; p < 3; p++) for (int jn = 0; jn < 6; jn++) for (float hold : holds) for (float defl : defls)
    for (float start : starts) {
      cases++;
      tw::Smooth sv; sv.limits(lim[jn][0]*pre[p], lim[jn][1]*pre[p], lim[jn][2]*pre[p]); sv.reset(start);
      tw::Stick st2;
      const int tRel = (int)(hold * 50);
      int lastCnt = (int)lroundf(start * 4096.0f * 50 / 1e6f), lastChange = tRel, rev = 0, dir = 0;
      for (int i = 0; i < 500; i++) {
        float c = st2.step(i < tRel ? defl * 512 : 0, 512, 0.02f);
        const float pA = sv.acc, pV = sv.vel, pP = sv.pos;
        sv.stepVel(c * sv.vmax, 0.02f, 500, 2500);
        // the arrival snap -- crawl -> exactly stopped -- is judged by how far it moves the pulse, not as jerk
        const bool settle = (sv.vel == 0 && sv.acc == 0 && pV != 0 && std::fabs(pV) <= sv.vmax * 0.06f);
        if (settle) { settleTicks++; worstSnapStep = std::max(worstSnapStep, std::fabs(sv.pos - pP - pV * 0.02f)); }
        else worstJ = std::max(worstJ, std::fabs(sv.acc - pA) / 0.02f / sv.jmax);
        if (sv.pos >= 2500.0f && pP < 2500.0f) worstArrive = std::max(worstArrive, std::fabs(pV) / sv.vmax);
        int cnt = (int)lroundf(sv.pos * 4096.0f * 50 / 1e6f);
        if (cnt != lastCnt) {
          int d = (cnt > lastCnt) ? 1 : -1;
          if (i > tRel) { lastChange = i; if (dir && d != dir) rev++; }
          dir = d;
        }
        lastCnt = cnt;
      }
      float tail = (lastChange - tRel) * 0.02f;
      worstTail = std::max(worstTail, tail);
      if (rev || tail > 1.5f) {
        bad++;
        printf("  BAD preset %d J%d start %.0f hold %.1fs defl %.1f: pulse reversed %d times, still changing %.2fs after release\n",
               p, jn + 1, start, hold, defl, rev, tail);
      }
    }
    printf("  %d/%d cases: pulse count reverses after release %s\n", bad, cases, bad ? "BAD" : "(none -- dead still)");
    printf("  latest pulse change %.2fs after release   peak jerk while moving %.2fx limit %s\n", worstTail, worstJ,
           worstJ <= 1.02f ? "ok" : "BAD");
    printf("  end stop reached at <= %.0f%% of max speed %s   final settle moves the pulse <= %.2f us (%s one 4.88 us count)\n",
           worstArrive * 100, worstArrive <= 0.06f ? "(eased in)" : "SLAMMED", worstSnapStep,
           worstSnapStep < 4.88f ? "under" : "OVER");
  }

  printf("\nvelocity mode: stick held hard into the end stop\n");
  {
    tw::Smooth s3; s3.limits(V, A, J); s3.reset(2400);
    float worst = 0, vAtStop = 0;
    for (int i = 0; i < 200; i++) {
      s3.stepVel(V, 0.02f, 500, 2500);
      worst = std::max(worst, s3.pos - 2500.0f);
      if (std::fabs(2500 - s3.pos) < 1.0f && vAtStop == 0) vAtStop = std::fabs(s3.vel);
    }
    printf("  overshoot past the stop %.4f us %s   arrival speed %.1f us/s (%.0f%% of max) %s\n", worst,
           worst <= 0.0f ? "(none)" : "OVER", vAtStop, 100 * vAtStop / V,
           vAtStop < V * 0.25f ? "eased in" : "SLAMMED");
    printf("  parked at %.2f us, v %.3f, a %.3f  %s\n", s3.pos, s3.vel, s3.acc,
           (s3.vel == 0 && s3.acc == 0) ? "quiet" : "still twitching");
  }
  return 0;
}
