// Raw Bluetooth Classic inquiry on the classic ESP32: list EVERY discoverable BR/EDR device nearby.
// This does not care about Bluepad32 or HID drivers — if the EvoFox is advertising over Bluetooth
// Classic at all, its name/address/Class-of-Device appear here. If it never appears, the pad is not
// offering Bluetooth (wrong mode, or it is a 2.4 GHz-dongle-only pad) and no firmware can reach it.
// COD decoding: major device class 0x05 = Peripheral; minor 0x08 = gamepad, 0x04 = joystick.
#include <Arduino.h>
#include "BluetoothSerial.h"

BluetoothSerial BT;
uint32_t round_ = 0;

void show(BTAdvertisedDevice *d) {
  uint32_t cod = d->getCOD();
  uint8_t major = (cod >> 8) & 0x1F, minor = (cod >> 2) & 0x3F;
  const char *kind = major == 0x05 ? (minor == 0x08 ? " <<< GAMEPAD" : (minor == 0x04 ? " <<< JOYSTICK" : " <<< PERIPHERAL"))
                                   : (major == 0x02 ? " (phone)" : (major == 0x04 ? " (audio)" : ""));
  Serial.printf("  %s  rssi %4d  cod 0x%06lX (major 0x%02X minor 0x%02X)  name \"%s\"%s\n",
                d->getAddress().toString().c_str(), d->getRSSI(), (unsigned long)cod, major, minor,
                d->getName().c_str(), kind);
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== Bluetooth CLASSIC inquiry — put the EvoFox in pairing mode ===");
  if (!BT.begin("ThenarScan", true)) {        // true = master/scanner role
    Serial.println("ERROR: Bluetooth Classic failed to start");
    while (true) delay(1000);
  }
  Serial.println("radio up, scanning in 10 s rounds...");
}

void loop() {
  BTScanResults *r = BT.discover(10000);
  Serial.printf("-- round %lu: %d discoverable device(s)\n", (unsigned long)++round_, r ? r->getCount() : 0);
  if (r)
    for (int i = 0; i < r->getCount(); i++) show(r->getDevice(i));
  BT.discoverClear();
}
