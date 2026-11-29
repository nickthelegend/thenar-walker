#pragma once
// Jerk-limited (S-curve) motion profiler + input conditioning, shared by the calibrator, the gamepad
// firmware and the robot firmware.
//
// WHY, in one paragraph. A plain "slew" -- cap the speed and step toward the target each tick -- starts
// and stops a joint INSTANTLY at full speed. On a 20-25 kg servo swinging an arm that is exactly what
// makes motion feel jerky, and the sudden current step is also what browns out a marginal supply.
// Limiting acceleration gives a trapezoidal speed profile that eases in and out; limiting jerk on top
// rounds the corners of that trapezoid into an S-curve, which is what actually feels smooth.
//
// Unit-agnostic: feed it microseconds or degrees, and give vmax/amax/jmax in that unit per second, per
// second squared, per second cubed. Call step() at a fixed rate (50 Hz suits a PCA9685 servo frame).
//
// The subtle part is braking. The obvious law, v = sqrt(2*a*d), assumes acceleration can reverse
// instantly. Under a jerk limit it cannot, so that law brakes too late and overshoots -- measurably:
// 96 us on a 600 us move at the calibration limits. brakeV() below instead uses the exact jerk-limited
// stopping distance, and step() judges it from the state the joint will be in once its current
// acceleration has bled off, not the state it is in now.
//
// SECOND SMOOTHNESS PASS (gamepad control). Three things were still visible on the real arm:
//   1. ACCELERATION CHATTER. Near the target the desired acceleration flips sign every tick, so the
//      jerk limit alternates +jmax/-jmax and the servo buzzes at half the frame rate. `alag` adds a
//      first-order lag on the DESIRED acceleration, which costs a few ms of response and removes it.
//   2. dt JITTER. A `millis()` loop gives dt = 20 or 21 ms, and a velocity integrated with a jittering
//      dt ripples. The fix lives in the caller (a fixed-step accumulator), but `step()` is written so a
//      constant dt is all it needs.
//   3. RAW STICK NOISE. A gamepad axis dithers by a few counts at rest and jumps in steps of ~4 when
//      moved slowly. Feeding that straight in as a velocity command puts the noise on the joint.
//      `Stick` below does deadzone + expo + a one-pole filter, so what reaches the profiler is smooth
//      before the profiler even starts work.
//
// Verified by firmware/tests/test_smooth.cpp: speed, acceleration and jerk limits all hold, residual
// overshoot stays under the PCA9685's own 4.88 us quantisation step (i.e. below what the hardware can
// express), and the chatter count at rest is zero.
#include <math.h>

namespace tw {

struct Smooth {
  float pos = 0, vel = 0, acc = 0;
  float vmax = 120, amax = 400, jmax = 3000;   // speed, acceleration and jerk limits
  // Lag on the DESIRED acceleration, in seconds. 0 restores the original (chattery) behaviour.
  // ~2 ticks (0.04 s at 50 Hz) kills the buzz without measurably hurting overshoot.
  float alag = 0.04f;
  float ades_f = 0;                            // filtered desired acceleration (state for alag)

  void reset(float p) { pos = p; vel = 0; acc = 0; ades_f = 0; }

  void limits(float v, float a, float j) { vmax = v; amax = a; jmax = j; }

  bool atRest(float eps = 0.5f) const { return fabsf(vel) < eps && fabsf(acc) < eps * 10.0f; }

  // Fastest speed from which we can still stop within distance d, respecting both amax and jmax.
  // Two regimes: below amax^2/jmax the acceleration ramp is triangular (never reaches amax), above it
  // the ramp saturates and the profile is trapezoidal.
  float brakeV(float d) const {
    d = fabsf(d);
    if (d <= 0.0f || amax <= 0.0f || jmax <= 0.0f) return 0.0f;
    const float vSwitch = amax * amax / jmax;
    const float vTri = cbrtf(d * d * jmax);              // d = v*sqrt(v/j)  ->  v = cbrt(d^2 * j)
    if (vTri <= vSwitch) return vTri;
    const float b = vSwitch;                             // v^2 + b*v - 2*amax*d = 0
    return 0.5f * (-b + sqrtf(b * b + 8.0f * amax * d));
  }

  // Advance one tick toward target and return the new position.
  float step(float target, float dt) {
    if (dt <= 0) return pos;

    // Braking must be judged from the state we will be in once the current acceleration has bled off,
    // which takes |acc|/jmax seconds. Judging it from the present state is what causes overshoot.
    const float ta = (jmax > 0) ? fabsf(acc) / jmax : 0.0f;
    const float pPred = pos + vel * ta + 0.5f * acc * ta * ta;
    const float vPred = vel + acc * ta;

    const float d = target - pPred;
    float vdes = brakeV(d);
    if (vdes > vmax) vdes = vmax;
    if (d < 0) vdes = -vdes;

    // Acceleration we would like, capped by amax...
    float ades = (vdes - vPred) / dt;
    if (ades > amax) ades = amax;
    if (ades < -amax) ades = -amax;

    // ...lagged, so the desired acceleration cannot flip sign on a single tick. Without this the
    // controller sits at the target alternating +amax/-amax every frame, which is an audible buzz on a
    // digital servo and heats it for nothing. The lag only ever makes |ades| smaller than the cap, so
    // it cannot break the amax limit.
    if (alag > 0.0f) {
      const float k = dt / (alag + dt);
      ades_f += (ades - ades_f) * k;
      ades = ades_f;
    } else {
      ades_f = ades;
    }

    // ...then let the acceleration itself only change so fast. This is the jerk limit, and it is the
    // difference between a trapezoid (abrupt at the corners) and an S-curve (smooth throughout).
    const float dmax = jmax * dt;
    float da = ades - acc;
    if (da > dmax) da = dmax;
    if (da < -dmax) da = -dmax;
    acc += da;

    vel += acc * dt;
    if (vel > vmax) vel = vmax;
    if (vel < -vmax) vel = -vmax;

    pos += vel * dt;

    // Settle: once within a tick of the target and crawling, snap and stop cleanly so the joint does
    // not sit there dithering by a microsecond, which makes a digital servo buzz and get hot.
    const float near = fabsf(vel) * dt + 0.25f;
    if (fabsf(target - pos) <= near && fabsf(vel) <= vmax * 0.05f) {
      pos = target;
      vel = 0;
      acc = 0;
      ades_f = 0;
    }
    return pos;
  }

  // VELOCITY MODE, for a held control (a gamepad stick, a hold-to-move button).
  //
  // Why this exists rather than reusing step(). The obvious way to drive a joint from a stick is to
  // move a target at the stick's rate and let step() chase it. That gives TWO lags in series, and the
  // measured result is ~100 us -- about 9 degrees -- behind the stick, with the joint still coasting
  // after the stick is released. It feels disconnected and sloppy, however smooth each piece is.
  // Commanding the velocity directly removes the chase entirely: in steady state the joint moves at
  // exactly the speed asked for, and the S-curve shaping now applies to the START and STOP of the
  // movement, which is the only place it was ever needed.
  //
  // lo/hi are the joint's hard end stops. The commanded speed is capped by the speed we could still
  // brake from before reaching them, so the joint EASES into its limit instead of slamming into it.
  float stepVel(float vcmd, float dt, float lo, float hi) {
    if (dt <= 0) return pos;
    if (vcmd > vmax) vcmd = vmax;
    if (vcmd < -vmax) vcmd = -vmax;

    // approach the end stops on the same jerk-limited braking curve as a position move
    const float room = (vcmd > 0) ? (hi - pos) : (pos - lo);
    const float cap = brakeV(room);
    if (fabsf(vcmd) > cap) vcmd = (vcmd > 0) ? cap : -cap;

    float ades = (vcmd - vel) / dt;
    if (ades > amax) ades = amax;
    if (ades < -amax) ades = -amax;

    if (alag > 0.0f) {
      const float k = dt / (alag + dt);
      ades_f += (ades - ades_f) * k;
      ades = ades_f;
    } else {
      ades_f = ades;
    }

    const float dmax = jmax * dt;
    float da = ades - acc;
    if (da > dmax) da = dmax;
    if (da < -dmax) da = -dmax;
    acc += da;

    vel += acc * dt;
    if (vel > vmax) vel = vmax;
    if (vel < -vmax) vel = -vmax;

    pos += vel * dt;

    // Hard stop at the limits. The brake cap above means we normally arrive at walking pace, but a
    // limit that moves (a speed preset change, a fresh calibration) must still be safe.
    if (pos < lo) { pos = lo; if (vel < 0) { vel = 0; acc = 0; ades_f = 0; } }
    if (pos > hi) { pos = hi; if (vel > 0) { vel = 0; acc = 0; ades_f = 0; } }

    // A released stick must come to a true stop, not creep by a microsecond a second.
    if (vcmd == 0 && fabsf(vel) < 0.75f && fabsf(acc) < 15.0f) { vel = 0; acc = 0; ades_f = 0; }
    return pos;
  }
};

// ---------------------------------------------------------------------------------------------------
// Gamepad axis conditioning: raw counts in, a clean -1..+1 command out.
//
//   deadzone  a stick at rest reads a few counts off centre, and a worn one much more. Below `dead`
//             the output is exactly zero, and the remaining range is re-stretched so the very first
//             movement past the deadzone does not jump.
//   expo      full travel still reaches 1.0, but the middle of the stick is gentler, which is what
//             makes fine positioning possible at all on a short-throw thumbstick.
//   tau       one-pole low-pass. A gamepad reports in coarse steps (~4 counts) at ~100 Hz; filtering
//             turns that staircase into a ramp before it ever becomes a velocity command.
struct Stick {
  float dead = 0.12f;    // fraction of full travel ignored at centre
  float expo = 0.55f;    // 0 = linear, 1 = fully cubic
  float tau = 0.07f;     // filter time constant, seconds
  float out = 0;         // filtered output, -1..+1

  // raw/full -> shaped, unfiltered
  float shape(float raw, float full) const {
    float x = (full > 0) ? raw / full : 0.0f;
    if (x > 1) x = 1;
    if (x < -1) x = -1;
    const float m = fabsf(x);
    if (m <= dead) return 0.0f;
    const float s = (m - dead) / (1.0f - dead);          // re-stretch to 0..1
    const float e = expo * s * s * s + (1.0f - expo) * s;  // blend cubic and linear
    return (x < 0) ? -e : e;
  }

  float step(float raw, float full, float dt) {
    const float want = shape(raw, full);
    if (dt <= 0) return out;
    const float k = (tau > 0) ? dt / (tau + dt) : 1.0f;
    out += (want - out) * k;
    if (fabsf(out) < 1e-4f) out = 0;                     // true zero, so a released stick really stops
    return out;
  }

  void reset() { out = 0; }
};

// First-order slew limiter, for things that are commanded as a level rather than a position --
// the wheel outputs, where a step change is a current spike through the gearboxes.
inline float slew(float cur, float want, float rate_per_s, float dt) {
  const float m = rate_per_s * dt;
  const float d = want - cur;
  if (d > m) return cur + m;
  if (d < -m) return cur - m;
  return want;
}

}  // namespace tw
