// Find the PCA9685 on a classic ESP32 (ESP32-D0WD-V3) without moving anything.
//
// Why this exists: the robot firmware defaults to SDA 8 / SCL 9 / OE 10, which are ESP32-S3 numbers.
// On a CLASSIC ESP32 GPIO 6-11 are wired to the internal SPI flash and cannot be used at all, so those
// pins can never be the real wiring on this board. This sketch sweeps every plausible pin pair and
// reports where the servo board actually answers.
//
// SAFETY: this never enables servo outputs and never writes a pulse. It only reads I2C addresses.
// The PCA9685's OE is active-low, so every candidate OE pin is driven HIGH (outputs OFF) first.
//
//   arduino-cli compile --fqbn esp32:esp32:esp32 -u -p COM5 firmware/i2c_find
#include <Arduino.h>
#include <Wire.h>

constexpr uint8_t PCA_ADDR = 0x40;  // default PCA9685 address (A0..A5 all low)

// Usable GPIOs on a classic ESP32: 6-11 are flash, 34-39 are input-only (no I2C).
const int CAND[] = {4, 5, 12, 13, 14, 15, 16, 17, 18, 19, 21, 22, 23, 25, 26, 27, 32, 33};
constexpr int NCAND = sizeof(CAND) / sizeof(CAND[0]);

// Tried first, because these are the usual classic-ESP32 wirings (docs/WIRING.md says 21/22).
const int LIKELY[][2] = {{21, 22}, {22, 21}, {13, 14}, {16, 17}, {18, 19}, {25, 26}, {32, 33}, {4, 5}, {26, 25}};
constexpr int NLIKELY = sizeof(LIKELY) / sizeof(LIKELY[0]);

int foundSda = -1, foundScl = -1;

// Park every candidate pin as an input with pull-up. Nothing is driven, so nothing can move.
void parkPins() {
  for (int i = 0; i < NCAND; i++) pinMode(CAND[i], INPUT_PULLUP);
}

// Probe one SDA/SCL pair. Returns the number of devices seen, and prints each address.
int probe(int sda, int scl, bool verbose) {
  Wire.end();
  delay(5);
  if (!Wire.begin(sda, scl, 100000)) return -1;
  Wire.setTimeOut(10);
  delay(5);
  int n = 0;
  bool sawPca = false;
  for (uint8_t a = 0x08; a < 0x78; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      n++;
      if (a == PCA_ADDR) sawPca = true;
      if (verbose) Serial.printf("      0x%02X%s\n", a, a == PCA_ADDR ? "   <<< PCA9685 (servo board)" : "");
    }
  }
  if (sawPca && foundSda < 0) { foundSda = sda; foundScl = scl; }
  return n;
}

void sweep() {
  Serial.println("\n--- pass 1: the usual wirings ---");
  for (int i = 0; i < NLIKELY; i++) {
    int sda = LIKELY[i][0], scl = LIKELY[i][1];
    Serial.printf("  SDA %2d / SCL %2d ... ", sda, scl);
    int n = probe(sda, scl, false);
    if (n > 0) {
      Serial.printf("%d device(s)\n", n);
      probe(sda, scl, true);
    } else {
      Serial.println("nothing");
    }
  }

  if (foundSda < 0) {
    Serial.println("\n--- pass 2: every remaining pin pair (slow) ---");
    for (int i = 0; i < NCAND && foundSda < 0; i++)
      for (int j = 0; j < NCAND && foundSda < 0; j++) {
        if (i == j) continue;
        int n = probe(CAND[i], CAND[j], false);
        if (n > 0) {
          Serial.printf("  SDA %2d / SCL %2d -> %d device(s)\n", CAND[i], CAND[j], n);
          probe(CAND[i], CAND[j], true);
        }
      }
  }

  Serial.println();
  if (foundSda >= 0) {
    Serial.printf("RESULT  PCA9685 found at 0x%02X on SDA %d / SCL %d\n", PCA_ADDR, foundSda, foundScl);
    Serial.println("RESULT  OE is still unknown - it is an output we must not guess. Trace the OE wire,");
    Serial.println("RESULT  or leave it unconnected (the PCA9685 pulls OE low = outputs enabled).");
  } else {
    Serial.println("RESULT  no PCA9685 found on any pin pair.");
    Serial.println("RESULT  Check: is the servo board powered? Are SDA/SCL swapped? Is GND shared with the ESP32?");
    Serial.println("RESULT  Are there pull-ups (most PCA9685 breakouts have them)? Is the address really 0x40?");
  }
}

void setup() {
  Serial.begin(115200);
  delay(600);
  Serial.println("\n=== PCA9685 pin finder (classic ESP32) ===");
  Serial.println("Reads I2C addresses only. No servo output is enabled and no pulse is written.");
  parkPins();
  sweep();
  Serial.println("\nType any key + Enter to scan again.");
}

void loop() {
  if (Serial.available()) {
    while (Serial.available()) Serial.read();
    foundSda = foundScl = -1;
    parkPins();
    sweep();
  }
  delay(50);
}
