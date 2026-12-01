// Thenar Walker: gamepad control of the 6-DoF arm (PCA9685) and the rover (Cytron MDD10A).
//
// Build with the BLUEPAD32 core, not the standard one -- the pad is a Bluetooth-Classic device and
// only Bluepad32 speaks to it:
//
//   arduino-cli compile --fqbn esp32-bluepad32:esp32:esp32 --libraries firmware/libraries -u -p COM5 firmware/thenar_pad
//
// THE PAD MUST BE IN SWITCH MODE. On the EvoFox One S that is `Y` + `Home`; it then pairs as a
// Nintendo Pro Controller (vid/pid 057E:2009). In its Android/iOS "MFI" mode it claims to be a real
// Xbox One S, Bluepad32 loads the Xbox driver, and no HID report ever arrives. If you have just
// changed the pad's mode, send `wipe` once over serial: Bluepad32 caches a bonded address's name and
// vid/pid next to its keys, so otherwise the pad comes back with its old identity and old parser.
//
// SAFETY, by design
//   * Servo outputs are OFF at boot. The arm is limp until you press X (or send `arm on`).
//   * Nothing moves without a calibration in NVS. Angles come from tw::ArmCal and every pulse is
//     clamped to that joint's recorded min/max, so a bad stick input cannot drive a joint into itself.
//   * PAD LOST (or no report for PAD_TIMEOUT_MS) obeys the RoboReach rule: wheels stop at once, arm
//     motion ceases where it is, servo PWM STAYS ON so the gripper keeps holding, and the robot is
//     latched disabled until a new valid command arrives -- which here means the sticks must be seen
//     centred again before they are believed. Reconnecting with a stick held does not lurch.
//   * The MDD10A pins are NOT yet confirmed on the real robot, so the drive stays DISABLED until you
//     send `drive on`. Wheels off the ground the first time.
//
// SMOOTHNESS -- what makes this not feel jerky (see tw_smooth.h for the detail)
//   1. Velocity, not position. The stick commands a SPEED that is fed to a jerk-limited S-curve, so
//      the joint runs at exactly the speed asked for with no standing lag. Moving a target and
//      chasing it, the obvious design, measures ~9 degrees behind the stick and coasts on release.
//   2. Every start and stop is an S-curve: acceleration AND its rate of change are both limited, so
//      there is no step in motor current and nothing slams.
//   3. Per-joint limits. The shoulder carries the whole arm against gravity and is deliberately the
//      slowest; the wrist roll is the fastest. One global speed would have to suit the worst joint.
//   4. Stick conditioning before any of that: deadzone, expo, and a one-pole filter, so the pad's
//      coarse ~4-count steps and its jitter at rest never reach a servo.
//   5. A FIXED timestep. A `millis() >= next` loop hands you dt = 20 or 21 ms, and a velocity
//      integrated with a jittering dt ripples. The tick below advances by exactly TICK_MS.
//   6. Easing into the end stops: the commanded speed is capped by what can still be braked from
//      before the recorded limit, so a joint held hard against its stop arrives at a crawl.
#include <Arduino.h>
#include <Bluepad32.h>
#include <Preferences.h>
#include <Wire.h>

#include "tw_armcal.h"
#include "tw_smooth.h"

// ---------------------------------------------------------------- wiring
// Classic ESP32 (ESP32-D0WD-V3): GPIO 6-11 are the internal SPI flash and can NEVER be used.
// Arm pins are CONFIRMED on the real robot: SDA 22 / SCL 21 (crossed vs docs/WIRING.md), OE 13.
// They are read from NVS "tw-armpins", which the calibrator writes, so this default is only a fallback.
int sdaPin = 22, sclPin = 21, oePin = 13;

// MDD10A, sign-magnitude: PWM + DIR per channel. Ch1 = both left motors, ch2 = both right.
// These are docs/WIRING.md's numbers and are NOT CONFIRMED -- hence driveAllowed = false until told.
int pwm1Pin = 25, dir1Pin = 26, pwm2Pin = 16, dir2Pin = 17;
bool driveAllowed = false;

constexpr uint8_t PCA = 0x40;
constexpr float PCA_CLOCK_HZ = 25000000;
constexpr float FRAME_HZ = 50;              // standard analogue servo frame
constexpr uint32_t TICK_MS = 20;            // 50 Hz: exactly one PCA update per servo frame
constexpr float DT = TICK_MS / 1000.0f;     // fixed timestep -- see smoothness note 5

constexpr float HARD_MIN = 500, HARD_MAX = 2500;

// MDD10A PWM: 20 kHz is above hearing and well inside the driver's spec.
constexpr uint32_t DRIVE_PWM_HZ = 20000;
constexpr uint8_t DRIVE_PWM_BITS = 10;      // 0..1023
constexpr int LEDC_CH1 = 0, LEDC_CH2 = 1;

// Link rules (RoboReach: on link loss wheels stop, arm stops, gripper keeps holding).
constexpr uint32_t PAD_TIMEOUT_MS = 300;

// Wheels: a step change in duty is a current spike through four plastic gearboxes. Ramp it.
// Matches DRIVE_ACCEL_PER_S in tw_robot.h: full scale in 0.4 s.
constexpr float DRIVE_ACCEL_PER_S = 2.5f;
constexpr float DRIVE_DEADBAND = 0.05f;
constexpr float SPEED_SCALE[3] = {0.35f, 0.65f, 1.0f};
constexpr float TURN_SCALE[3] = {0.5f, 0.75f, 1.0f};
constexpr float SPIN_MIN = 0.35f;           // skid steer needs ~30 % duty to break away at all

// ---------------------------------------------------------------- per-joint motion limits
// us/s, us/s^2, us/s^3 at the normal speed preset. At a typical 11 us/deg, 480 us/s is about 44 deg/s.
// The shoulder is slowest on purpose: it holds the whole arm up against gravity, so it is the joint
// where a fast start both looks worst and draws the biggest current spike.
struct Lim { float v, a, j; };
const Lim JOINT_LIM[6] = {
    {480, 1300, 6000},   // J1 base pan      -- swings the whole arm's inertia
    {400, 1000, 4500},   // J2 shoulder lift -- heaviest, fights gravity
    {480, 1300, 6000},   // J3 elbow
    {600, 1800, 9000},   // J4 wrist flex
    {700, 2200, 11000},  // J5 wrist roll    -- almost no load
    {500, 1500, 7000},   // J6 gripper
};
// Speed presets (d-pad up/down). Scaling v, a and j together keeps the S-curve the same SHAPE, just
// faster or slower -- scaling only v would make the fast preset feel abrupt.
const float PRESET[3] = {0.45f, 1.0f, 1.7f};
const char *PRESET_NAME[3] = {"precise", "normal", "fast"};

const char *JOINT_NAME[6] = {"J1 pan", "J2 shoulder", "J3 elbow", "J4 wrist flex", "J5 wrist roll", "J6 gripper"};

// ---------------------------------------------------------------- state
tw::ArmCal cal;
bool calOk = false;
bool pcaOk = false;

tw::Smooth joint[6];           // one profiler per joint, state = the joint's commanded pulse
tw::Stick stk[4];              // LX, LY, RX, RY
bool armOn = false;            // are servo outputs enabled
bool homing = false;           // A pressed: position-mode move to the base pose
bool stopLatch = true;         // boot latched: sticks must be seen centred before they are believed
enum Mode : uint8_t { M_ARM = 0, M_DRIVE = 1 };
Mode mode = M_ARM;
int preset = 1;

float wheel[2] = {0, 0};       // current, after ramping
ControllerPtr pad = nullptr;
uint32_t lastReport = 0;       // when the pad last gave us data
uint32_t nextTick = 0;
uint32_t lastStatus = 0;
uint32_t poseDirtyAt = 0;      // when the pose last changed (for the throttled NVS save)
bool poseDirty = false;

// previous edge-detect state
uint8_t pDpad = 0;
uint16_t pBtn = 0;
uint8_t pMisc = 0;

// `watch` prints the conditioned inputs and the resulting commands whenever they change. It drives
// nothing, so it is the way to confirm the whole chain -- pad, mapping, mixing -- with the arm limp
// and the wheels disabled, before anything can move.
bool watching = false;

// ---------------------------------------------------------------- PCA9685
bool pcaWrite(uint8_t r, uint8_t v) {
  Wire.beginTransmission(PCA);
  Wire.write(r);
  Wire.write(v);
  return Wire.endTransmission() == 0;
}

// The 12-bit count last written to each channel. A channel is written ONLY when its count changes:
// the PCA9685 keeps generating the same pulse on its own, so a joint at rest gets no I2C traffic at
// all. That rules the ESP32 out as the cause of any movement at a standstill -- if a joint hunts
// while `watch` shows no pulse change for it, the hunting is inside the servo (power, inertia,
// backlash), not in this code.
constexpr uint16_t CNT_NONE = 0xFFFF;
uint16_t lastCnt[6] = {CNT_NONE, CNT_NONE, CNT_NONE, CNT_NONE, CNT_NONE, CNT_NONE};
uint32_t cntChanges[6] = {0, 0, 0, 0, 0, 0};   // pulse changes per joint since boot, for `show`
bool pulseChanged = false;                      // any joint's pulse changed this tick

void pcaOffCh(int ch) {
  Wire.beginTransmission(PCA);
  Wire.write(uint8_t(6 + 4 * ch));
  Wire.write(0); Wire.write(0); Wire.write(0); Wire.write(0x10);   // LED_OFF_H bit4 = full off
  Wire.endTransmission();
  lastCnt[ch] = CNT_NONE;          // so the next pulse is always written
}

void pcaPulse(int ch, float us) {
  if (us < HARD_MIN) us = HARD_MIN;
  if (us > HARD_MAX) us = HARD_MAX;
  uint16_t cnt = (uint16_t)lroundf(us * 4096.0f * FRAME_HZ / 1000000.0f);
  if (cnt > 4095) cnt = 4095;
  if (cnt == lastCnt[ch]) return;  // unchanged: the chip is already sending exactly this
  if (lastCnt[ch] != CNT_NONE) { cntChanges[ch]++; pulseChanged = true; }
  lastCnt[ch] = cnt;
  Wire.beginTransmission(PCA);
  Wire.write(uint8_t(6 + 4 * ch));
  Wire.write(0); Wire.write(0);
  Wire.write(cnt & 0xFF); Wire.write(cnt >> 8);
  Wire.endTransmission();
}

bool pcaInit() {
  Wire.end();
  delay(5);
  Wire.begin(sdaPin, sclPin, 400000);
  Wire.setTimeOut(20);
  Wire.beginTransmission(PCA);
  if (Wire.endTransmission() != 0) return false;
  uint8_t prescale = (uint8_t)lroundf(PCA_CLOCK_HZ / (4096.0f * FRAME_HZ)) - 1;   // 121 at 50 Hz
  pcaWrite(0x00, 0x10);        // sleep (prescale is only writable asleep)
  pcaWrite(0xFE, prescale);
  pcaWrite(0x00, 0x20);        // wake, auto-increment
  delay(5);
  pcaWrite(0x00, 0xA0);        // restart + auto-increment
  for (int i = 0; i < 6; i++) pcaOffCh(i);
  return true;
}

void outputsEnabled(bool on) { digitalWrite(oePin, on ? LOW : HIGH); }   // OE is active-low

// ---------------------------------------------------------------- NVS
void loadPins() {
  Preferences p;
  if (p.begin("tw-armpins", true)) {
    sdaPin = p.getInt("sda", sdaPin);
    sclPin = p.getInt("scl", sclPin);
    oePin = p.getInt("oe", oePin);
    p.end();
  }
  if (p.begin("tw-drvpins", true)) {
    pwm1Pin = p.getInt("pwm1", pwm1Pin);
    dir1Pin = p.getInt("dir1", dir1Pin);
    pwm2Pin = p.getInt("pwm2", pwm2Pin);
    dir2Pin = p.getInt("dir2", dir2Pin);
    driveAllowed = p.getBool("on", false);
    p.end();
  }
}

void saveDrivePins() {
  Preferences p;
  if (p.begin("tw-drvpins", false)) {
    p.putInt("pwm1", pwm1Pin); p.putInt("dir1", dir1Pin);
    p.putInt("pwm2", pwm2Pin); p.putInt("dir2", dir2Pin);
    p.putBool("on", driveAllowed);
    p.end();
  }
}

// Remember where the arm was left, so ARM ON resumes that pose instead of snapping to the base one.
// A servo gives us no position feedback, so the first pulse after power-up always makes it move; the
// only way to make that movement SMALL is to know roughly where it already is.
void savePose() {
  float us[6];
  for (int i = 0; i < 6; i++) us[i] = joint[i].pos;
  Preferences p;
  if (p.begin("tw-armpose", false)) {
    p.putBytes("us", us, sizeof us);
    p.end();
  }
  poseDirty = false;
}

bool loadPose() {
  float us[6];
  Preferences p;
  if (!p.begin("tw-armpose", true)) return false;
  bool ok = p.getBytesLength("us") == sizeof us && p.getBytes("us", us, sizeof us) == sizeof us;
  p.end();
  if (!ok) return false;
  for (int i = 0; i < 6; i++) {
    if (!(us[i] >= cal.min_us[i] && us[i] <= cal.max_us[i])) return false;   // also rejects NaN
  }
  for (int i = 0; i < 6; i++) joint[i].reset(us[i]);
  return true;
}

// ---------------------------------------------------------------- drive (MDD10A)
void driveAttach() {
  if (!driveAllowed) return;
  pinMode(dir1Pin, OUTPUT);
  pinMode(dir2Pin, OUTPUT);
  digitalWrite(dir1Pin, LOW);
  digitalWrite(dir2Pin, LOW);
  // Bluepad32 4.1.0 is built on arduino-esp32 2.x, so this is the ledcSetup/ledcAttachPin API.
  ledcSetup(LEDC_CH1, DRIVE_PWM_HZ, DRIVE_PWM_BITS);
  ledcSetup(LEDC_CH2, DRIVE_PWM_HZ, DRIVE_PWM_BITS);
  ledcAttachPin(pwm1Pin, LEDC_CH1);
  ledcAttachPin(pwm2Pin, LEDC_CH2);
  ledcWrite(LEDC_CH1, 0);
  ledcWrite(LEDC_CH2, 0);
}

void driveWrite(float l, float r) {
  if (!driveAllowed) return;
  const int full = (1 << DRIVE_PWM_BITS) - 1;
  digitalWrite(dir1Pin, l < 0 ? HIGH : LOW);
  digitalWrite(dir2Pin, r < 0 ? HIGH : LOW);
  ledcWrite(LEDC_CH1, (uint32_t)lroundf(fabsf(l) * full));
  ledcWrite(LEDC_CH2, (uint32_t)lroundf(fabsf(r) * full));
}

// Skid steer mixing, same as tw_robot.h: turning scrubs the tyres sideways, so rotation gets its own
// scale and a breakaway floor -- a gentle stick still turns, without making the precise preset twitchy.
void mixDrive(float throttle, float turn, float &l, float &r) {
  if (fabsf(throttle) < DRIVE_DEADBAND) throttle = 0;
  if (fabsf(turn) < DRIVE_DEADBAND) turn = 0;
  throttle *= SPEED_SCALE[preset];
  turn *= TURN_SCALE[preset];
  if (throttle == 0 && turn != 0) {       // pure spin: below the breakaway duty nothing happens at all
    float m = fabsf(turn);
    if (m < SPIN_MIN) turn = (turn > 0 ? SPIN_MIN : -SPIN_MIN);
  }
  l = throttle - turn;
  r = throttle + turn;
  float m = fmaxf(1.0f, fmaxf(fabsf(l), fabsf(r)));
  l /= m;
  r /= m;
}

// ---------------------------------------------------------------- arm helpers
void applyLimits() {
  for (int i = 0; i < 6; i++) {
    joint[i].limits(JOINT_LIM[i].v * PRESET[preset], JOINT_LIM[i].a * PRESET[preset],
                    JOINT_LIM[i].j * PRESET[preset]);
  }
}

void armEnable(bool on) {
  if (on && !calOk) {
    Serial.println("ERR no calibration in NVS -- flash firmware/arm_calib and calibrate first");
    return;
  }
  if (on && !pcaOk) {
    Serial.println("ERR no PCA9685 -- check power, GND and `pins`");
    return;
  }
  armOn = on;
  homing = false;
  if (on) {
    // Write the pulses BEFORE enabling the outputs, so the first thing each servo ever sees is the
    // pose we intend -- not a stale register from the last run.
    for (int i = 0; i < 6; i++) pcaPulse(i, joint[i].pos);
    outputsEnabled(true);
    Serial.println("OK arm ON (holding the resumed pose)");
  } else {
    outputsEnabled(false);
    for (int i = 0; i < 6; i++) pcaOffCh(i);
    Serial.println("OK arm LIMP");
  }
}

void stopEverything(const char *why) {
  // RoboReach rule: wheels stop, arm motion ceases where it is, the gripper KEEPS HOLDING (so servo
  // PWM stays on), and we stay latched until a new valid command arrives.
  wheel[0] = wheel[1] = 0;
  driveWrite(0, 0);
  for (int i = 0; i < 6; i++) { joint[i].vel = 0; joint[i].acc = 0; joint[i].ades_f = 0; }
  for (int i = 0; i < 4; i++) stk[i].reset();
  homing = false;
  stopLatch = true;
  Serial.printf("STOP (%s) -- wheels off, arm frozen, gripper still holding. Centre the sticks to resume.\n", why);
}

// ---------------------------------------------------------------- the control tick
void controlTickInner();

void controlTick() {
  pulseChanged = false;
  uint16_t cntBefore[6];
  for (int i = 0; i < 6; i++) cntBefore[i] = lastCnt[i];
  controlTickInner();

  // `watch`: every pulse that actually changed, to the 12-bit count. With the arm ON and hands off
  // the pad, this must print NOTHING. If a joint visibly hunts while nothing prints, the ESP32 is
  // sending it a rock-steady pulse and the hunting is inside the servo.
  if (watching && pulseChanged) {
    Serial.print("PULSE");
    for (int i = 0; i < 6; i++)
      if (lastCnt[i] != cntBefore[i] && lastCnt[i] != CNT_NONE)
        Serial.printf("  J%d %u (%.0fus)", i + 1, lastCnt[i], lastCnt[i] * 1000000.0f / (4096.0f * FRAME_HZ));
    Serial.println();
  }
}

void controlTickInner() {
  // ---- is the pad alive?
  const bool live = pad && pad->isConnected() && (millis() - lastReport) < PAD_TIMEOUT_MS;
  if (!live) {
    if (!stopLatch) stopEverything("pad lost");
    if (armOn) for (int i = 0; i < 6; i++) pcaPulse(i, joint[i].pos);   // keep holding, do not go limp
    return;
  }

  const uint16_t btn = pad->buttons();
  const uint8_t dpad = (uint8_t)pad->dpad();
  const uint8_t misc = (uint8_t)pad->miscButtons();
  const uint16_t btnDown = btn & ~pBtn;        // rising edges only
  const uint8_t dpadDown = dpad & ~pDpad;
  const uint8_t miscDown = misc & ~pMisc;
  pBtn = btn; pDpad = dpad; pMisc = misc;

  // ---- raw axes, conditioned (deadzone + expo + filter). Full scale on Bluepad32 is +-512.
  // Y is inverted here so "push the stick away from you" is positive on both the arm and the wheels.
  const float lx = stk[0].step(pad->axisX(), 512.0f, DT);
  const float ly = stk[1].step(-pad->axisY(), 512.0f, DT);
  const float rx = stk[2].step(pad->axisRX(), 512.0f, DT);
  const float ry = stk[3].step(-pad->axisRY(), 512.0f, DT);

  // ---- STOP (B) and the latch
  if (btnDown & (1 << 1)) { stopEverything("B pressed"); return; }
  if (stopLatch) {
    // "Stays disabled until a NEW valid command arrives": here, the sticks must be seen centred, so a
    // pad that reconnects with a stick held -- or one that was held when you hit STOP -- cannot lurch.
    const bool centred = lx == 0 && ly == 0 && rx == 0 && ry == 0;
    if (centred) {
      stopLatch = false;
      Serial.println("OK sticks centred -- control resumed");
    } else {
      if (armOn) for (int i = 0; i < 6; i++) pcaPulse(i, joint[i].pos);
      return;
    }
  }

  // ---- mode and preset
  if (miscDown & (1 << 1)) {                   // SELECT / "-" : toggle ARM <-> DRIVE
    mode = (mode == M_ARM) ? M_DRIVE : M_ARM;
    for (int i = 0; i < 6; i++) { joint[i].vel = 0; joint[i].acc = 0; joint[i].ades_f = 0; }
    wheel[0] = wheel[1] = 0;
    driveWrite(0, 0);
    homing = false;
    Serial.printf("OK mode %s\n", mode == M_ARM ? "ARM" : "DRIVE");
  }
  if ((dpadDown & (1 << 0)) && preset < 2) {    // d-pad UP
    preset++; applyLimits();
    Serial.printf("OK speed %s\n", PRESET_NAME[preset]);
  }
  if ((dpadDown & (1 << 1)) && preset > 0) {    // d-pad DOWN
    preset--; applyLimits();
    Serial.printf("OK speed %s\n", PRESET_NAME[preset]);
  }
  if (btnDown & (1 << 2)) armEnable(!armOn);    // X : arm on / limp
  if (btnDown & (1 << 0)) {                     // A : go home (the calibrated base pose)
    if (armOn) { homing = true; Serial.println("OK homing to the base pose"); }
  }

  // ---- velocity commands, one per joint, in us/s
  float vq[6] = {0, 0, 0, 0, 0, 0};
  if (mode == M_ARM) {
    vq[0] = lx * joint[0].vmax;      // left stick X  -> base pan
    vq[1] = ly * joint[1].vmax;      // left stick Y  -> shoulder
    vq[2] = ry * joint[2].vmax;      // right stick Y -> elbow
    vq[3] = rx * joint[3].vmax;      // right stick X -> wrist flex
    // d-pad left/right -> wrist roll. A button is a step input; the S-curve is what makes it gentle.
    if (dpad & (1 << 2)) vq[4] = joint[4].vmax;        // RIGHT
    if (dpad & (1 << 3)) vq[4] = -joint[4].vmax;       // LEFT
  }
  // The gripper works in BOTH modes -- you want to be able to adjust your hold while driving.
  if (btn & (1 << 4)) vq[5] = -joint[5].vmax;          // L1 : close
  if (btn & (1 << 5)) vq[5] = joint[5].vmax;           // R1 : open

  // any stick or joint input cancels a homing move, so you are never fighting it
  for (int i = 0; i < 6; i++) if (vq[i] != 0) homing = false;

  // ---- advance the arm
  if (armOn && pcaOk) {
    for (int i = 0; i < 6; i++) {
      float us;
      if (homing) {
        us = joint[i].step(cal.zero_us[i], DT);        // position mode: a definite destination
      } else {
        us = joint[i].stepVel(vq[i], DT, cal.min_us[i], cal.max_us[i]);
      }
      pcaPulse(i, us);
    }
    if (homing) {
      bool done = true;
      for (int i = 0; i < 6; i++) if (!(joint[i].pos == cal.zero_us[i] && joint[i].atRest())) done = false;
      if (done) { homing = false; Serial.println("OK at base pose"); }
    }
    // Only a pulse that actually changed makes the pose worth saving. (This used to be set on every
    // tick, which rewrote flash every 3 s forever with the arm sitting still.)
    if (pulseChanged) { poseDirty = true; poseDirtyAt = millis(); }
  }

  // ---- advance the wheels
  float wantL = 0, wantR = 0;
  if (mode == M_DRIVE) mixDrive(ly, -lx, wantL, wantR);   // turn > 0 = left, same as the phone protocol
  wheel[0] = tw::slew(wheel[0], wantL, DRIVE_ACCEL_PER_S, DT);
  wheel[1] = tw::slew(wheel[1], wantR, DRIVE_ACCEL_PER_S, DT);
  driveWrite(wheel[0], wheel[1]);

  if (watching) {
    static char last[160] = "";
    char now_s[160];
    snprintf(now_s, sizeof now_s,
             "%s  L(%+.2f,%+.2f) R(%+.2f,%+.2f) btn %04X dpad %02X misc %02X | vq %+.0f %+.0f %+.0f %+.0f %+.0f %+.0f"
             " | wheels %+.2f %+.2f",
             mode == M_ARM ? "ARM  " : "DRIVE", lx, ly, rx, ry, btn, dpad, misc, vq[0], vq[1], vq[2], vq[3], vq[4],
             vq[5], wheel[0], wheel[1]);
    if (strcmp(now_s, last)) {
      strncpy(last, now_s, sizeof last - 1);
      Serial.println(now_s);
    }
  }
}

// ---------------------------------------------------------------- Bluepad32 callbacks
void onConnected(ControllerPtr c) {
  ControllerProperties p = c->getProperties();
  Serial.println();
  Serial.printf("*** PAD CONNECTED \"%s\"  vid/pid %04X:%04X  model %d\n", c->getModelName().c_str(), p.vendor_id,
                p.product_id, c->getModel());
  if (p.vendor_id == 0x045E) {
    Serial.println("    WARNING: this is the Xbox/MFI identity -- no reports will arrive.");
    Serial.println("    Put the pad in SWITCH mode (Y + Home), then send `wipe` and re-pair.");
  }
  pad = c;
  lastReport = millis();
  stopLatch = true;             // never inherit a held stick from before the connection
  for (int i = 0; i < 4; i++) stk[i].reset();
  c->playDualRumble(0, 200, 0x60, 0x60);
}

void onDisconnected(ControllerPtr c) {
  if (c == pad) pad = nullptr;
  Serial.println("*** PAD DISCONNECTED");
  stopEverything("pad disconnected");
}

// ---------------------------------------------------------------- serial console
void showHelp() {
  Serial.println(F(
      "\n=== thenar_pad ===\n"
      "  GAMEPAD  (pad must be in SWITCH mode: Y + Home)\n"
      "    -  (SELECT)        toggle ARM / DRIVE mode\n"
      "    X                  arm ON / LIMP          B   STOP (latches)\n"
      "    A                  home to the base pose\n"
      "    d-pad UP/DOWN      speed: precise / normal / fast\n"
      "    L1 / R1            gripper close / open   (works in BOTH modes)\n"
      "  ARM MODE\n"
      "    left stick  X/Y    J1 base pan / J2 shoulder\n"
      "    right stick X/Y    J4 wrist flex / J3 elbow\n"
      "    d-pad LEFT/RIGHT   J5 wrist roll\n"
      "  DRIVE MODE\n"
      "    left stick  Y/X    throttle / turn        (arm frozen but still holding)\n"
      "  SPARE, reserved for the rover and whatever comes next\n"
      "    Y, + (START), Home, ThumbL, ThumbR, L2, R2, and the right stick in DRIVE mode.\n"
      "    L2/R2 are DIGITAL in Switch mode (a Pro Controller's ZL/ZR are buttons), so they read as\n"
      "    buttons bits 6 and 7 -- do not design an analogue trigger onto them.\n"
      "  SERIAL\n"
      "    show                     state, calibration and pins\n"
      "    arm on | arm off         same as X\n"
      "    stop                     same as B\n"
      "    home                     same as A\n"
      "    speed 0|1|2              precise / normal / fast\n"
      "    watch [off]              live inputs + commands, drives nothing (test the mapping safely)\n"
      "    pins <sda> <scl> <oe>    arm I2C wiring (saved; shared with the calibrator)\n"
      "    drvpins <p1> <d1> <p2> <d2>   MDD10A wiring (saved)\n"
      "    drive on | drive off     enable the wheels at all -- OFF until the pins are confirmed\n"
      "    wipe                     forget BT bonds (do this after changing the pad's MODE)\n"));
}

void showState() {
  Serial.println();
  Serial.printf("  mode %s   arm %s   speed %s   stop latch %s   drive %s\n", mode == M_ARM ? "ARM" : "DRIVE",
                armOn ? "ON" : "LIMP", PRESET_NAME[preset], stopLatch ? "SET" : "clear",
                driveAllowed ? "enabled" : "DISABLED (pins unconfirmed)");
  Serial.printf("  pad %s", pad && pad->isConnected() ? pad->getModelName().c_str() : "none");
  if (pad && pad->isConnected()) Serial.printf("   last report %lu ms ago", (unsigned long)(millis() - lastReport));
  Serial.println();
  Serial.printf("  PCA9685 %s on SDA %d / SCL %d, OE %d\n", pcaOk ? "found" : "NOT FOUND", sdaPin, sclPin, oePin);
  Serial.printf("  MDD10A PWM1 %d DIR1 %d  PWM2 %d DIR2 %d\n", pwm1Pin, dir1Pin, pwm2Pin, dir2Pin);
  if (!calOk) {
    Serial.println("  CALIBRATION MISSING -- the arm cannot be enabled. Flash firmware/arm_calib.");
    return;
  }
  Serial.println("  joint              min      now      max   us/deg  deg now   v limit  pulse changes");
  for (int i = 0; i < 6; i++) {
    float q = (joint[i].pos - cal.zero_us[i]) / (cal.us_per_deg[i] * cal.sign[i]);
    Serial.printf("  %-14s %8.1f %8.1f %8.1f %8.3f %8.1f %8.0f  %lu\n", JOINT_NAME[i], cal.min_us[i], joint[i].pos,
                  cal.max_us[i], cal.us_per_deg[i], q, joint[i].vmax, (unsigned long)cntChanges[i]);
  }
  Serial.println("  (pulse changes only rise while a joint is being driven -- at rest they must stand still)");
  Serial.printf("  wheels L %+.2f  R %+.2f\n", wheel[0], wheel[1]);
}

void handle(char *line) {
  while (*line == ' ') line++;
  char *end = line + strlen(line);
  while (end > line && (end[-1] == ' ' || end[-1] == '\r' || end[-1] == '\n')) *--end = 0;
  if (!*line) return;

  char *arg = strchr(line, ' ');
  if (arg) *arg++ = 0;

  if (!strcmp(line, "?") || !strcmp(line, "help")) { showHelp(); return; }
  if (!strcmp(line, "show")) { showState(); return; }
  if (!strcmp(line, "stop")) { stopEverything("serial"); return; }
  if (!strcmp(line, "home")) {
    if (!armOn) Serial.println("ERR arm is limp");
    else { homing = true; Serial.println("OK homing"); }
    return;
  }
  if (!strcmp(line, "arm")) {
    if (arg && !strcmp(arg, "on")) armEnable(true);
    else if (arg && !strcmp(arg, "off")) armEnable(false);
    else Serial.println("usage: arm on | arm off");
    return;
  }
  if (!strcmp(line, "speed")) {
    int v = arg ? atoi(arg) : -1;
    if (v >= 0 && v <= 2) { preset = v; applyLimits(); }
    Serial.printf("OK speed %s\n", PRESET_NAME[preset]);
    return;
  }
  if (!strcmp(line, "watch")) {
    watching = !(arg && !strcmp(arg, "off"));
    Serial.printf("OK watch %s\n", watching ? "on -- prints inputs and commands, drives nothing" : "off");
    return;
  }
  if (!strcmp(line, "wipe")) {
    BP32.forgetBluetoothKeys();
    Serial.println("OK bonds wiped -- put the pad in pairing mode (and in SWITCH mode: Y + Home)");
    return;
  }
  if (!strcmp(line, "pins")) {
    int a = 0, b = 0, c = 0;
    if (arg && sscanf(arg, "%d %d %d", &a, &b, &c) == 3) {
      for (int i = 0; i < 3; i++) {
        int p = (i == 0) ? a : (i == 1 ? b : c);
        if (p >= 6 && p <= 11) { Serial.printf("ERR GPIO %d is internal flash on a classic ESP32\n", p); return; }
      }
      armEnable(false);
      sdaPin = a; sclPin = b; oePin = c;
      pinMode(oePin, OUTPUT);
      outputsEnabled(false);
      Preferences p2;
      if (p2.begin("tw-armpins", false)) {
        p2.putInt("sda", sdaPin); p2.putInt("scl", sclPin); p2.putInt("oe", oePin);
        p2.end();
      }
      pcaOk = pcaInit();
      Serial.printf("OK pins SDA %d SCL %d OE %d -- PCA9685 %s\n", sdaPin, sclPin, oePin, pcaOk ? "found" : "NOT FOUND");
    } else {
      Serial.printf("usage: pins <sda> <scl> <oe>   (now %d %d %d)\n", sdaPin, sclPin, oePin);
    }
    return;
  }
  if (!strcmp(line, "drvpins")) {
    int a = 0, b = 0, c = 0, d = 0;
    if (arg && sscanf(arg, "%d %d %d %d", &a, &b, &c, &d) == 4) {
      int all[4] = {a, b, c, d};
      for (int i = 0; i < 4; i++) {
        if (all[i] >= 6 && all[i] <= 11) { Serial.printf("ERR GPIO %d is internal flash\n", all[i]); return; }
        if (all[i] == sdaPin || all[i] == sclPin || all[i] == oePin) {
          Serial.printf("ERR GPIO %d is already the arm's I2C/OE wiring\n", all[i]);
          return;
        }
        if (all[i] >= 34) { Serial.printf("ERR GPIO %d is input-only on a classic ESP32\n", all[i]); return; }
      }
      driveWrite(0, 0);
      pwm1Pin = a; dir1Pin = b; pwm2Pin = c; dir2Pin = d;
      saveDrivePins();
      driveAttach();
      Serial.printf("OK MDD10A PWM1 %d DIR1 %d PWM2 %d DIR2 %d\n", pwm1Pin, dir1Pin, pwm2Pin, dir2Pin);
    } else {
      Serial.printf("usage: drvpins <pwm1> <dir1> <pwm2> <dir2>   (now %d %d %d %d)\n", pwm1Pin, dir1Pin, pwm2Pin,
                    dir2Pin);
    }
    return;
  }
  if (!strcmp(line, "drive")) {
    if (arg && !strcmp(arg, "on")) {
      driveAllowed = true;
      saveDrivePins();
      driveAttach();
      Serial.println("OK wheels ENABLED. First time: wheels OFF THE GROUND, check each direction.");
    } else if (arg && !strcmp(arg, "off")) {
      driveWrite(0, 0);
      driveAllowed = false;
      saveDrivePins();
      Serial.println("OK wheels disabled");
    } else {
      Serial.println("usage: drive on | drive off");
    }
    return;
  }
  Serial.printf("ERR unknown \"%s\" -- type ? for help\n", line);
}

// ---------------------------------------------------------------- arduino
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.printf("\n=== Thenar Walker gamepad control -- Bluepad32 %s ===\n", BP32.firmwareVersion());

  loadPins();
  pinMode(oePin, OUTPUT);
  outputsEnabled(false);            // servo outputs OFF before anything else happens

  calOk = tw::armcal_load(cal);
  if (!calOk) {
    tw::armcal_defaults(cal);
    Serial.println("WARNING: no valid calibration in NVS \"tw-armcal\". The arm cannot be enabled.");
    Serial.println("         Flash firmware/arm_calib, calibrate all six joints, `save`, then come back.");
  }
  for (int i = 0; i < 6; i++) joint[i].reset(cal.zero_us[i]);
  if (calOk && loadPose()) Serial.println("Resumed the arm pose this board was left in.");
  applyLimits();

  pcaOk = pcaInit();
  Serial.printf("PCA9685 %s at 0x%02X on SDA %d / SCL %d.\n", pcaOk ? "found" : "NOT FOUND", PCA, sdaPin, sclPin);
  if (driveAllowed) driveAttach();
  else Serial.println("Wheels are DISABLED (MDD10A pins unconfirmed). `drive on` when you are ready.");

  BP32.setup(&onConnected, &onDisconnected);
  BP32.enableVirtualDevice(false);
  BP32.enableNewBluetoothConnections(true);
  Serial.println("Waiting for the pad. It must be in SWITCH mode (Y + Home).");
  showHelp();
  nextTick = millis();
}

void loop() {
  BP32.update();
  if (pad && pad->isConnected() && pad->hasData()) lastReport = millis();

  static char line[96];
  static size_t n = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') { line[n] = 0; handle(line); n = 0; }
    else if (n < sizeof(line) - 1) line[n++] = c;
  }

  // FIXED timestep. Advancing nextTick by exactly TICK_MS (rather than resetting it to millis()) is
  // what keeps dt constant; a dt that wobbles between 20 and 21 ms puts ripple straight onto the
  // integrated velocity, which you can see on the arm at low speed.
  const uint32_t now = millis();
  if ((int32_t)(now - nextTick) >= 0) {
    nextTick += TICK_MS;
    if ((int32_t)(now - nextTick) > (int32_t)(4 * TICK_MS)) nextTick = now + TICK_MS;   // after a long stall, resync
    controlTick();
  }

  // Throttled pose save: NVS has limited write endurance, so only once the arm has been still a while.
  if (poseDirty && millis() - poseDirtyAt > 3000) {
    bool moving = false;
    for (int i = 0; i < 6; i++) if (!joint[i].atRest()) moving = true;
    if (!moving) savePose();
    else poseDirtyAt = millis();
  }

  if (millis() - lastStatus > 5000) {
    lastStatus = millis();
    if (!pad || !pad->isConnected())
      Serial.printf("beat  no pad   arm %s   drive %s\n", armOn ? "ON" : "LIMP",
                    driveAllowed ? "enabled" : "disabled");
  }
}
