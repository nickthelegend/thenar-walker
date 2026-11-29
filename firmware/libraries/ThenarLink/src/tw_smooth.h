#pragma once
// Jerk-limited (S-curve) motion profiler, shared by the calibrator and the robot firmware.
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
// acceleration has bled off, not the state it is in now. Verified by firmware/tests/test_smooth.cpp:
// speed, acceleration and jerk limits all hold, and residual overshoot stays under the PCA9685's own
// 4.88 us quantisation step, i.e. below what the hardware can even express.
#include <math.h>

namespace tw {

struct Smooth {
  float pos = 0, vel = 0, acc = 0;
  float vmax = 120, amax = 400, jmax = 3000;   // speed, acceleration and jerk limits

  void reset(float p) { pos = p; vel = 0; acc = 0; }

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
    }
    return pos;
  }
};

}  // namespace tw
