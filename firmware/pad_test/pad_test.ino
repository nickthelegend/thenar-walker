// Pair test: EvoFox One S -> classic ESP32 (ESP32-D0WD-V3) via Bluepad32.
// The classic ESP32 HAS Bluetooth Classic (BR/EDR), so Switch-style pads that an ESP32-S3 can never
// see are pairable here. Prints every pad that connects and live stick/button values.
// Nothing else is driven: no motors, no servos. Diagnostic only.
#include <Arduino.h>
#include <Bluepad32.h>

ControllerPtr pad = nullptr;
uint32_t lastPrint = 0;

void onConnected(ControllerPtr c) {
  ControllerProperties p = c->getProperties();
  Serial.printf("\n*** CONNECTED: \"%s\"  addr %02X:%02X:%02X:%02X:%02X:%02X  vid/pid %04X:%04X  gamepad=%d\n\n",
                c->getModelName().c_str(), p.btaddr[0], p.btaddr[1], p.btaddr[2], p.btaddr[3], p.btaddr[4], p.btaddr[5],
                p.vendor_id, p.product_id, c->isGamepad());
  pad = c;
  c->playDualRumble(0, 250, 0x80, 0x80);   // buzz so you know which pad took
}

void onDisconnected(ControllerPtr c) {
  if (c == pad) pad = nullptr;
  Serial.println("*** DISCONNECTED");
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.printf("\n=== Bluepad32 pad test — firmware %s ===\n", BP32.firmwareVersion());
  BP32.setup(&onConnected, &onDisconnected);
  // keys are KEPT across reboots: once the pad has bonded, switching it on reconnects it by itself
  BP32.enableVirtualDevice(false);
  BP32.enableNewBluetoothConnections(true);
  Serial.println("Put the EvoFox in PAIRING mode (hold HOME/pair until the lights run fast). Waiting...");
}

void loop() {
  if (BP32.update() && pad && pad->isConnected() && pad->isGamepad() && millis() - lastPrint > 200) {
    lastPrint = millis();
    Serial.printf("L(%5d,%5d) R(%5d,%5d) btn 0x%04X dpad 0x%02X misc 0x%02X L2 %4d R2 %4d\n",
                  pad->axisX(), pad->axisY(), pad->axisRX(), pad->axisRY(), pad->buttons(), pad->dpad(),
                  pad->miscButtons(), pad->brake(), pad->throttle());
  }
  delay(5);
}
