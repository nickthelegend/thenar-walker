// Pair + report test: Bluetooth-Classic gamepad -> classic ESP32 (ESP32-D0WD-V3) via Bluepad32.
// The classic ESP32 HAS Bluetooth Classic (BR/EDR), so Switch-style pads an ESP32-S3 can never see
// are pairable here. Nothing else is driven: no motors, no servos. Diagnostic only.
//
// Build with the BLUEPAD32 core, not the standard one:
//   arduino-cli compile --fqbn esp32-bluepad32:esp32:esp32 -u -p COM5 firmware/pad_test
//
// What to look for:
//   hasData=0 forever  -> no HID reports are reaching us at all (link/driver/L2CAP problem)
//   hasData=1, all 0   -> reports arrive but the wrong parser decodes them (vid/pid or name match)
//   values move        -> it works; the printed CHANGE lines give you the button mapping
#include <Arduino.h>
#include <Bluepad32.h>

// Set to 1 when you change the pad's MODE (e.g. EvoFox X+Home MFI -> Y+Home Switch). Bluepad32 caches each
// bonded address's name/vid/pid alongside its keys, so a re-paired pad otherwise comes back with its OLD
// identity and the OLD parser. Wiping the keys forces a fresh interrogation. Set back to 0 for normal use,
// otherwise the pad must be re-paired after every reboot.
#define WIPE_KEYS 0

ControllerPtr pad = nullptr;
uint32_t lastBeat = 0;
bool everHadData = false, everMoved = false;

// last printed sample, so we only shout when something actually changes
struct Sample {
  int32_t lx, ly, rx, ry;
  uint16_t btn;
  uint8_t dpad, misc;
  int32_t l2, r2;
  bool operator!=(const Sample &o) const {
    return lx != o.lx || ly != o.ly || rx != o.rx || ry != o.ry || btn != o.btn || dpad != o.dpad ||
           misc != o.misc || l2 != o.l2 || r2 != o.r2;
  }
};
Sample prev = {0, 0, 0, 0, 0, 0, 0, 0, 0};
bool havePrev = false;

void onConnected(ControllerPtr c) {
  ControllerProperties p = c->getProperties();
  Serial.println();
  Serial.printf("*** CONNECTED  \"%s\"\n", c->getModelName().c_str());
  Serial.printf("    addr      %02X:%02X:%02X:%02X:%02X:%02X\n", p.btaddr[0], p.btaddr[1], p.btaddr[2], p.btaddr[3],
                p.btaddr[4], p.btaddr[5]);
  Serial.printf("    vid/pid   %04X:%04X\n", p.vendor_id, p.product_id);
  Serial.printf("    model     %d  (which parser Bluepad32 picked)\n", c->getModel());
  Serial.printf("    isGamepad %d   slot %d\n", c->isGamepad(), c->index());
  Serial.println("    -> press every stick, button, dpad direction and trigger now");
  Serial.println();
  pad = c;
  c->playDualRumble(0, 250, 0x80, 0x80);  // buzz so you know which pad took
}

void onDisconnected(ControllerPtr c) {
  if (c == pad) pad = nullptr;
  Serial.println("*** DISCONNECTED");
  havePrev = false;
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.printf("\n=== Bluepad32 pad test — firmware %s ===\n", BP32.firmwareVersion());
  BP32.setup(&onConnected, &onDisconnected);
#if WIPE_KEYS
  BP32.forgetBluetoothKeys();
  Serial.println("bonding keys WIPED — the pad must be put into pairing mode again");
#else
  // keys are KEPT across reboots: once the pad has bonded, switching it on reconnects it by itself
#endif
  BP32.enableVirtualDevice(false);
  BP32.enableNewBluetoothConnections(true);
  Serial.println("Put the pad in PAIRING mode (hold HOME until the lights run fast). Waiting...");
}

void loop() {
  BP32.update();

  if (pad && pad->isConnected()) {
    if (pad->hasData()) everHadData = true;

    Sample s = {pad->axisX(),       pad->axisY(),  pad->axisRX(),   pad->axisRY(), pad->buttons(),
                (uint8_t)pad->dpad(), (uint8_t)pad->miscButtons(), pad->brake(),  pad->throttle()};

    // only print when something changes -> one line per actual input, easy to map
    if (!havePrev || s != prev) {
      havePrev = true;
      prev = s;
      if (s.lx || s.ly || s.rx || s.ry || s.btn || s.dpad || s.misc || s.l2 || s.r2) everMoved = true;
      Serial.printf("CHANGE  L(%5d,%5d) R(%5d,%5d) btn 0x%04X dpad 0x%02X misc 0x%02X L2 %4d R2 %4d\n", s.lx, s.ly,
                    s.rx, s.ry, s.btn, s.dpad, s.misc, s.l2, s.r2);
    }
  }

  // once a second, say what we know even when nothing is moving
  if (millis() - lastBeat > 1000) {
    lastBeat = millis();
    if (!pad || !pad->isConnected())
      Serial.println("beat  no pad connected");
    else
      Serial.printf("beat  connected  hasData=%d everHadData=%d everMoved=%d  model=%d \"%s\"\n", pad->hasData(),
                    everHadData, everMoved, pad->getModel(), pad->getModelName().c_str());
  }
  delay(2);
}
