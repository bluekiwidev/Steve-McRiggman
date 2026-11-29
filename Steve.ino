#include "HX711.h"

// ---------- Pins ----------
const uint8_t DOUT_PIN = 3;
const uint8_t SCK_PIN  = 2;

// ---------- Settings ----------
float calibrationFactor = -7050.0;   // Change via calibration (send 'c')
const float START_THRESHOLD_N = 2.0; // Force at which a test is considered started
const float BREAK_DROP_RATIO  = 0.50;// Break = force falls below 50% of peak
const float G = 9.80665;

HX711 scale;

float peakN = 0;
bool testing = false;
bool broken  = false;

void tare() {
  Serial.println(F("Taring... keep the load cell unloaded"));
  scale.tare(20);
  peakN = 0; testing = false; broken = false;
  Serial.println(F("Ready. Start pulling."));
}

void calibrate() {
  Serial.println(F("Remove all load, then send any character"));
  while (!Serial.available()) {}
  while (Serial.available()) Serial.read();
  scale.set_scale();
  scale.tare(20);

  Serial.println(F("Hang a known mass, then send its mass in kg (e.g. 2.5)"));
  while (!Serial.available()) {}
  float knownKg = Serial.parseFloat();
  while (Serial.available()) Serial.read();

  long raw = scale.get_value(20);          // offset-corrected raw reading
  calibrationFactor = raw / (knownKg * G); // counts per Newton
  scale.set_scale(calibrationFactor);
  Serial.print(F("Calibration factor: "));
  Serial.println(calibrationFactor, 4);
  Serial.println(F("Copy this into calibrationFactor in the sketch."));
  tare();
}

void setup() {
  Serial.begin(115200);
  scale.begin(DOUT_PIN, SCK_PIN);
  scale.set_scale(calibrationFactor);   // counts per Newton
  Serial.println(F("Commands: t = tare/reset, c = calibrate"));
  tare();
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 't') tare();
    else if (c == 'c') calibrate();
  }

  if (!scale.is_ready()) return;

  float forceN = scale.get_units(1);   // single sample for fast response

  if (!broken) {
    if (forceN > peakN) peakN = forceN;
    if (!testing && forceN > START_THRESHOLD_N) testing = true;

    if (testing && forceN < peakN * BREAK_DROP_RATIO) {
      broken = true;
      Serial.println();
      Serial.print(F("*** BREAK DETECTED ***  Peak force: "));
      Serial.print(peakN, 2);
      Serial.print(F(" N  ("));
      Serial.print(peakN / G, 3);
      Serial.println(F(" kgf)"));
      Serial.println(F("Send 't' to reset for the next hook."));
    }
  }

  // Serial Plotter format
  Serial.print(F("Force_N:"));
  Serial.print(forceN, 2);
  Serial.print(F(",Peak_N:"));
  Serial.println(peakN, 2);
}