// Arm calibration for the 6-DoF arm on a PCA9685, driven by typed serial commands.
// Classic ESP32 (ESP32-D0WD-V3) build:
//
//   arduino-cli compile --fqbn esp32:esp32:esp32 --libraries firmware/libraries -u -p COM5 firmware/arm_calib
//
// Open a serial monitor at 115200 (line ending: Newline) and type `?`.
//
// WHAT IT IS FOR
//   For each joint you record three pulses -- MIN, MAX and BASE (the pose that means angle 0) -- plus how
//   many degrees lie between MIN and MAX. From those it derives the scale (us/deg) and writes a tw::ArmCal
//   record to NVS "tw-armcal", which is the same record thenar_phone and pi/ already read.
//
// SAFETY, by design
//   * Outputs are OFF at boot (OE high) and after `off`. A servo with no pulse is limp.
//   * Only ONE joint is ever driven: selecting a joint releases the previous one.
//   * A newly selected joint is NOT jumped anywhere. It starts limp; `hold` begins driving it at the
//     pulse you name, so it never snaps to a position you did not choose.
//   * Every move goes through the jerk-limited profiler, so nothing slams. `g` is slow on purpose.
//   * Pulses are clamped to HARD_MIN..HARD_MAX at all times.
//   * `off` and an empty line both stop motion immediately.
//
// RECOMMENDED ORDER PER JOINT
//   j 0            select it (still limp)
//   hold 1500      start driving at mid-travel; it will move gently to 1500 if it was elsewhere
//   + / -          nudge to one safe mechanical end -- STOP BEFORE IT STRAINS
//   min            record it
//   + / -          nudge to the other safe end
//   max            record it
//   + / -          nudge to the pose that should read 0 degrees
//   base           record it
//   span 180       how many degrees lie between MIN and MAX (measure it; 180 is only a default)
//   sign +         flip to - if positive angles should go the other way
//   off            release the joint
//   ... repeat for joints 1..5, then:   show   save
#include <Arduino.h>
#include <Preferences.h>
#include <Wire.h>

#include "tw_armcal.h"
#include "tw_smooth.h"

// ---------------------------------------------------------------- wiring (classic ESP32)
// GPIO 6-11 are the internal SPI flash on this chip and can NEVER be used. 21/22/13 match docs/WIRING.md.
// Change at runtime with `pins <sda> <scl> <oe>`; saved to NVS "tw-armpins", which thenar_phone also reads.
int sdaPin = 21, sclPin = 22, oePin = 13;

constexpr uint8_t PCA = 0x40;
constexpr float PCA_CLOCK_HZ = 25000000;   // same constant as the rest of the project, so pulses match
constexpr float FRAME_HZ = 50;             // standard analogue servo frame
constexpr uint32_t TICK_MS = 20;           // 50 Hz: one PCA update per servo frame

// Absolute safety rails. Nothing below ever commands a pulse outside these, whatever you type.
constexpr float HARD_MIN = 500, HARD_MAX = 2500;
constexpr float START_US = 1500;           // mid-travel on essentially every hobby servo

// Calibration speed: deliberately gentle. ~27 deg/s at a typical 11 us/deg.
constexpr float CAL_V = 300, CAL_A = 900, CAL_J = 4000;      // us/s, us/s^2, us/s^3
// Demo speed for `sweep` / `home`: slower still.
constexpr float DEMO_V = 200, DEMO_A = 600, DEMO_J = 2500;

const char *JOINT_NAME[6] = {"J1 base pan", "J2 shoulder", "J3 elbow", "J4 wrist flex", "J5 wrist roll", "J6 gripper"};

tw::ArmCal cal;
tw::Smooth prof;

int sel = -1;                // selected joint, -1 = none
bool driving = false;        // is the selected joint being given a pulse
int sweepLeg = 0;            // 0 = not sweeping, 1 = to min, 2 = to max, 3 = back to base
float target = START_US;     // where the profiler is heading
float nudge = 10;            // us per +/-
float spanDeg[6];            // degrees between min and max, per joint
bool haveMin[6], haveMax[6], haveBase[6];
uint32_t lastTick = 0;
bool pcaOk = false;

// ---------------------------------------------------------------- PCA9685
bool pcaWrite(uint8_t r, uint8_t v) {
  Wire.beginTransmission(PCA);
  Wire.write(r);
  Wire.write(v);
  return Wire.endTransmission() == 0;
}

// Stop a channel driving entirely (full-off bit) -> that servo goes limp.
void pcaOff(int ch) {
  Wire.beginTransmission(PCA);
  Wire.write(uint8_t(6 + 4 * ch));
  Wire.write(0); Wire.write(0); Wire.write(0); Wire.write(0x10);   // LED_OFF_H bit4 = full off
  Wire.endTransmission();
}

void pcaPulse(int ch, float us) {
  if (us < HARD_MIN) us = HARD_MIN;
  if (us > HARD_MAX) us = HARD_MAX;
  uint16_t cnt = (uint16_t)lroundf(us * 4096.0f * FRAME_HZ / 1000000.0f);
  if (cnt > 4095) cnt = 4095;
  Wire.beginTransmission(PCA);
  Wire.write(uint8_t(6 + 4 * ch));
  Wire.write(0); Wire.write(0);                       // ON  = 0
  Wire.write(cnt & 0xFF); Wire.write(cnt >> 8);       // OFF = count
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
  pcaWrite(0x00, 0x10);           // MODE1: sleep (prescale is only writable asleep)
  pcaWrite(0xFE, prescale);
  pcaWrite(0x00, 0x20);           // MODE1: wake, auto-increment
  delay(5);
  pcaWrite(0x00, 0xA0);           // restart + auto-increment
  for (int i = 0; i < 6; i++) pcaOff(i);
  return true;
}

void outputsEnabled(bool on) { digitalWrite(oePin, on ? LOW : HIGH); }   // OE is active-low

// ---------------------------------------------------------------- state
void releaseAll() {
  driving = false;
  for (int i = 0; i < 6; i++) pcaOff(i);
  outputsEnabled(false);
}

void savePins() {
  Preferences p;
  if (p.begin("tw-armpins", false)) {
    p.putInt("sda", sdaPin); p.putInt("scl", sclPin); p.putInt("oe", oePin);
    p.end();
  }
}

void loadPins() {
  Preferences p;
  if (p.begin("tw-armpins", true)) {
    sdaPin = p.getInt("sda", sdaPin); sclPin = p.getInt("scl", sclPin); oePin = p.getInt("oe", oePin);
    p.end();
  }
}

// us/deg derived from the recorded ends and the span you measured.
float slopeOf(int i) {
  if (!haveMin[i] || !haveMax[i] || spanDeg[i] <= 0) return 0;
  return (cal.max_us[i] - cal.min_us[i]) / spanDeg[i];
}

void recomputeJoint(int i) {
  float s = slopeOf(i);
  if (s > 0) cal.us_per_deg[i] = s;
  bool ok = haveMin[i] && haveMax[i] && haveBase[i] && s >= 3.0f && s <= 20.0f &&
            cal.min_us[i] < cal.zero_us[i] && cal.zero_us[i] < cal.max_us[i];
  if (ok) cal.done_mask |= (1 << i);
  else    cal.done_mask &= ~(1 << i);
}

void showTable() {
  Serial.println();
  Serial.println("  joint            min      base      max    us/deg  span   sign  done");
  for (int i = 0; i < 6; i++) {
    float s = slopeOf(i);
    Serial.printf("  %-14s %7.1f %9.1f %8.1f %9.3f %5.0f  %+2d    %s\n", JOINT_NAME[i],
                  haveMin[i] ? cal.min_us[i] : NAN, haveBase[i] ? cal.zero_us[i] : NAN,
                  haveMax[i] ? cal.max_us[i] : NAN, s, spanDeg[i], (int)cal.sign[i],
                  (cal.done_mask >> i) & 1 ? "yes" : "no");
  }
  if (cal.done_mask == 0x3F) {
    Serial.println("\n  all six joints calibrated -- `save` writes them to the robot's NVS");
  } else {
    Serial.print("\n  still missing:");
    for (int i = 0; i < 6; i++)
      if (!((cal.done_mask >> i) & 1)) {
        Serial.printf(" J%d(", i + 1);
        if (!haveMin[i]) Serial.print("min ");
        if (!haveMax[i]) Serial.print("max ");
        if (!haveBase[i]) Serial.print("base ");
        float s = slopeOf(i);
        if (haveMin[i] && haveMax[i] && (s < 3.0f || s > 20.0f)) Serial.print("span? ");
        Serial.print(")");
      }
    Serial.println();
  }
  Serial.printf("  pins: SDA %d  SCL %d  OE %d   PCA9685 %s\n", sdaPin, sclPin, oePin,
                pcaOk ? "found" : "NOT FOUND");
}

void help() {
  Serial.println(F(
      "\n=== arm calibration ===\n"
      "  SETUP\n"
      "    scan                 list I2C addresses on the current pins\n"
      "    pins <sda> <scl> <oe>  set and save the wiring, then re-init\n"
      "  CALIBRATE  (one joint at a time)\n"
      "    j <0-5>              select a joint (stays LIMP until you `hold`)\n"
      "    hold [us]            start driving the selected joint (default 1500 = mid travel)\n"
      "    g <us>               move smoothly to an absolute pulse\n"
      "    + [n] / - [n]        nudge by the step (or by n microseconds)\n"
      "    step <us>            set the nudge size (now 10)\n"
      "    min | max | base     record the current pulse for the selected joint\n"
      "    span <deg>           degrees between MIN and MAX for this joint (default 180)\n"
      "    sign + | sign -      which way positive angles go\n"
      "    off                  release everything (all joints limp)\n"
      "  CHECK AND KEEP\n"
      "    show                 print the table\n"
      "    save | load          write to / read from NVS \"tw-armcal\"\n"
      "    home                 move the selected joint gently to its BASE\n"
      "    sweep                slow min -> max -> base on the selected joint\n"
      "    q <deg>              move the selected joint to an angle, using the calibration\n"
      "    speed <v> <a> <j>    profiler limits in us/s, us/s^2, us/s^3 (now 300 900 4000)\n"
      "  An empty line stops motion where it is."));
}

// ---------------------------------------------------------------- commands
void cmdSelect(int i) {
  if (i < 0 || i > 5) { Serial.println("ERR joint must be 0..5"); return; }
  releaseAll();
  sel = i;
  Serial.printf("OK selected %s (channel %d) -- LIMP. `hold` to start driving it.\n", JOINT_NAME[i], i);
}

void cmdHold(float us) {
  if (sel < 0) { Serial.println("ERR select a joint first: j <0-5>"); return; }
  if (!pcaOk) { Serial.println("ERR no PCA9685 -- run `scan`, check power and GND"); return; }
  if (us < HARD_MIN) us = HARD_MIN;
  if (us > HARD_MAX) us = HARD_MAX;
  // Start the profiler AT the commanded pulse so the first frame is exactly that -- no jump.
  prof.reset(us);
  target = us;
  driving = true;
  outputsEnabled(true);
  pcaPulse(sel, us);
  Serial.printf("OK driving %s at %.0f us. Nudge with + / - (step %.0f).\n", JOINT_NAME[sel], us, nudge);
}

void cmdGo(float us) {
  if (!driving) { Serial.println("ERR not driving -- `hold` first"); return; }
  if (us < HARD_MIN) us = HARD_MIN;
  if (us > HARD_MAX) us = HARD_MAX;
  target = us;
  Serial.printf("OK -> %.0f us\n", us);
}

void cmdRecord(const char *what) {
  if (sel < 0) { Serial.println("ERR select a joint first"); return; }
  if (!driving) { Serial.println("ERR not driving -- nothing to record"); return; }
  float us = prof.pos;
  if (!strcmp(what, "min"))       { cal.min_us[sel] = us; haveMin[sel] = true; }
  else if (!strcmp(what, "max"))  { cal.max_us[sel] = us; haveMax[sel] = true; }
  else                            { cal.zero_us[sel] = us; haveBase[sel] = true; }
  // keep min < max whichever order they were recorded in
  if (haveMin[sel] && haveMax[sel] && cal.min_us[sel] > cal.max_us[sel]) {
    float t = cal.min_us[sel]; cal.min_us[sel] = cal.max_us[sel]; cal.max_us[sel] = t;
    Serial.println("   (min/max were the wrong way round -- swapped)");
  }
  recomputeJoint(sel);
  Serial.printf("OK %s %s = %.1f us\n", JOINT_NAME[sel], what, us);
  if (haveMin[sel] && haveMax[sel]) {
    float s = slopeOf(sel);
    Serial.printf("   travel %.0f us over %.0f deg -> %.3f us/deg%s\n", cal.max_us[sel] - cal.min_us[sel],
                  spanDeg[sel], s, (s < 3.0f || s > 20.0f) ? "   <-- out of range, check `span`" : "");
  }
}

void cmdSave() {
  for (int i = 0; i < 6; i++) recomputeJoint(i);
  if (cal.done_mask != 0x3F) {
    Serial.println("ERR not all six joints are done -- `show` lists what is missing.");
    Serial.println("    (save anyway with `save!` if you mean to finish later)");
    return;
  }
  if (tw::armcal_save(cal)) Serial.println("OK saved to NVS \"tw-armcal\" -- thenar_phone and pi/ will use it");
  else Serial.println("ERR save failed");
}

void handle(char *line) {
  // trim
  while (*line == ' ') line++;
  char *end = line + strlen(line);
  while (end > line && (end[-1] == ' ' || end[-1] == '\r' || end[-1] == '\n')) *--end = 0;

  if (!*line) {                       // empty line = stop where you are
    if (driving) { target = prof.pos; sweepLeg = 0; Serial.println("OK stopped"); }
    return;
  }

  char *arg = strchr(line, ' ');
  if (arg) *arg++ = 0;
  float v = arg ? atof(arg) : 0;

  if (!strcmp(line, "?") || !strcmp(line, "help")) { help(); return; }
  if (!strcmp(line, "show")) { showTable(); return; }
  if (!strcmp(line, "off")) { releaseAll(); Serial.println("OK all joints limp"); return; }
  if (!strcmp(line, "j")) { cmdSelect(arg ? atoi(arg) : -1); return; }
  if (!strcmp(line, "hold")) { cmdHold(arg ? v : START_US); return; }
  if (!strcmp(line, "g")) { cmdGo(v); return; }
  if (!strcmp(line, "step")) { if (v > 0) nudge = v; Serial.printf("OK step %.0f us\n", nudge); return; }
  if (!strcmp(line, "+")) { cmdGo(target + (arg && v ? v : nudge)); return; }
  if (!strcmp(line, "-")) { cmdGo(target - (arg && v ? v : nudge)); return; }
  if (!strcmp(line, "min") || !strcmp(line, "max") || !strcmp(line, "base")) { cmdRecord(line); return; }
  if (!strcmp(line, "span")) {
    if (sel < 0) { Serial.println("ERR select a joint first"); return; }
    if (v >= 20 && v <= 360) spanDeg[sel] = v;
    recomputeJoint(sel);
    Serial.printf("OK %s span %.0f deg -> %.3f us/deg\n", JOINT_NAME[sel], spanDeg[sel], slopeOf(sel));
    return;
  }
  if (!strcmp(line, "sign")) {
    if (sel < 0) { Serial.println("ERR select a joint first"); return; }
    if (arg && (*arg == '-' || *arg == '+')) cal.sign[sel] = (*arg == '-') ? -1 : 1;
    Serial.printf("OK %s sign %+d\n", JOINT_NAME[sel], (int)cal.sign[sel]);
    return;
  }
  if (!strcmp(line, "speed")) {
    float a = 0, j = 0;
    if (arg) sscanf(arg, "%f %f %f", &v, &a, &j);
    if (v > 0 && a > 0 && j > 0) prof.limits(v, a, j);
    Serial.printf("OK speed v=%.0f a=%.0f j=%.0f us/s^(1,2,3)\n", prof.vmax, prof.amax, prof.jmax);
    return;
  }
  if (!strcmp(line, "home")) {
    if (sel < 0 || !haveBase[sel]) { Serial.println("ERR need a selected joint with a recorded base"); return; }
    prof.limits(DEMO_V, DEMO_A, DEMO_J);
    cmdGo(cal.zero_us[sel]);
    return;
  }
  if (!strcmp(line, "q")) {
    if (sel < 0 || !((cal.done_mask >> sel) & 1)) { Serial.println("ERR this joint is not calibrated yet"); return; }
    float us = tw::armcal_pulse(cal, sel, v);
    if (!tw::armcal_pulse_ok(cal, sel, us)) {
      Serial.printf("ERR %.1f deg -> %.0f us is outside the recorded %.0f..%.0f\n", v, us, cal.min_us[sel],
                    cal.max_us[sel]);
      return;
    }
    cmdGo(us);
    return;
  }
  if (!strcmp(line, "sweep")) {
    if (sel < 0 || !((cal.done_mask >> sel) & 1)) { Serial.println("ERR this joint is not calibrated yet"); return; }
    if (!driving) { Serial.println("ERR not driving -- `hold` first"); return; }
    Serial.println("OK sweeping min -> max -> base (slow). Empty line to stop.");
    prof.limits(DEMO_V, DEMO_A, DEMO_J);
    sweepLeg = 1;
    cmdGo(cal.min_us[sel]);
    return;
  }
  if (!strcmp(line, "scan")) {
    pcaOk = pcaInit();
    Serial.printf("I2C on SDA %d / SCL %d:\n", sdaPin, sclPin);
    int n = 0;
    for (uint8_t a = 0x08; a < 0x78; a++) {
      Wire.beginTransmission(a);
      if (Wire.endTransmission() == 0) {
        n++;
        Serial.printf("  0x%02X%s\n", a, a == PCA ? "   <<< PCA9685" : "");
      }
    }
    if (!n) Serial.println("  nothing -- check power, GND shared with the ESP32, and SDA/SCL not swapped");
    return;
  }
  if (!strcmp(line, "pins")) {
    int a = 0, b = 0, c = 0;
    if (arg && sscanf(arg, "%d %d %d", &a, &b, &c) == 3) {
      for (int p : {a, b, c})
        if (p >= 6 && p <= 11) { Serial.printf("ERR GPIO %d is internal flash on a classic ESP32\n", p); return; }
      releaseAll();
      sdaPin = a; sclPin = b; oePin = c;
      pinMode(oePin, OUTPUT);
      outputsEnabled(false);
      savePins();
      pcaOk = pcaInit();
      Serial.printf("OK pins SDA %d SCL %d OE %d -- PCA9685 %s\n", sdaPin, sclPin, oePin, pcaOk ? "found" : "NOT FOUND");
    } else {
      Serial.printf("usage: pins <sda> <scl> <oe>   (now %d %d %d)\n", sdaPin, sclPin, oePin);
    }
    return;
  }
  if (!strcmp(line, "load")) {
    if (tw::armcal_load(cal)) {
      for (int i = 0; i < 6; i++) {
        haveMin[i] = haveMax[i] = haveBase[i] = true;
        if (cal.us_per_deg[i] > 0) spanDeg[i] = (cal.max_us[i] - cal.min_us[i]) / cal.us_per_deg[i];
      }
      Serial.println("OK loaded from NVS");
      showTable();
    } else {
      Serial.println("ERR nothing valid stored");
    }
    return;
  }
  if (!strcmp(line, "save")) { cmdSave(); return; }
  if (!strcmp(line, "save!")) {
    if (tw::armcal_save(cal)) Serial.println("OK saved (incomplete -- the robot will refuse it until all six are done)");
    return;
  }
  Serial.printf("ERR unknown command \"%s\" -- type ? for help\n", line);
}

// ---------------------------------------------------------------- arduino
void setup() {
  Serial.begin(115200);
  delay(600);

  tw::armcal_defaults(cal);
  for (int i = 0; i < 6; i++) { spanDeg[i] = 180; haveMin[i] = haveMax[i] = haveBase[i] = false; }
  cal.done_mask = 0;
  prof.limits(CAL_V, CAL_A, CAL_J);

  loadPins();
  pinMode(oePin, OUTPUT);
  outputsEnabled(false);        // servo outputs OFF before anything else happens

  Serial.println("\n=== Thenar Walker arm calibration ===");
  Serial.println("All joints are LIMP. Nothing moves until you select a joint and type `hold`.");
  pcaOk = pcaInit();
  if (!pcaOk)
    Serial.printf("WARNING: no PCA9685 at 0x%02X on SDA %d / SCL %d. Run `scan`, or `pins <sda> <scl> <oe>`.\n", PCA,
                  sdaPin, sclPin);
  else
    Serial.printf("PCA9685 found at 0x%02X on SDA %d / SCL %d.\n", PCA, sdaPin, sclPin);
  help();
  lastTick = millis();
}

void loop() {
  static char line[96];
  static size_t n = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      line[n] = 0;
      handle(line);
      n = 0;
    } else if (n < sizeof(line) - 1) {
      line[n++] = c;
    }
  }

  uint32_t now = millis();
  if (now - lastTick >= TICK_MS) {
    float dt = (now - lastTick) / 1000.0f;
    lastTick = now;
    if (driving && sel >= 0 && pcaOk) {
      float us = prof.step(target, dt);
      pcaPulse(sel, us);

      // `sweep` walks itself on to the next leg once this one has arrived and settled
      if (sweepLeg && prof.pos == target && prof.atRest()) {
        if (sweepLeg == 1)      { sweepLeg = 2; target = cal.max_us[sel]; }
        else if (sweepLeg == 2) { sweepLeg = 3; target = cal.zero_us[sel]; }
        else                    { sweepLeg = 0; prof.limits(CAL_V, CAL_A, CAL_J); Serial.println("OK sweep done"); }
      }
    }
  }
}
