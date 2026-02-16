#include <Wire.h>
#include "Adafruit_TCS34725.h"

Adafruit_TCS34725 tcs = Adafruit_TCS34725(
  TCS34725_INTEGRATIONTIME_50MS,
  TCS34725_GAIN_4X
);

void setup() {
  Serial.begin(115200);
  delay(500);

  if (!tcs.begin()) {
    Serial.println("TCS34725 NOT FOUND!");
    while (1);
  }

  Serial.println("TCS34725 Ready");

  // Enable LED for consistent readings
  tcs.setInterrupt(false);
}

void loop() {
  uint16_t r_raw, g_raw, b_raw, c_raw;
  tcs.getRawData(&r_raw, &g_raw, &b_raw, &c_raw);

  // Avoid divide-by-zero
  float sum = r_raw + g_raw + b_raw;
  if (sum == 0) sum = 1;

  // ---- NORMALIZED RGB (0 - 255) ----
  float r = (r_raw / sum) * 255.0;
  float g = (g_raw / sum) * 255.0;
  float b = (b_raw / sum) * 255.0;

  // ---- LUX & COLOR TEMP ----
  float lux = tcs.calculateLux(r_raw, g_raw, b_raw);
  float ct  = tcs.calculateColorTemperature_dn40(r_raw, g_raw, b_raw, c_raw);

  Serial.println("----- RAW -----");
  Serial.print("R: "); Serial.print(r_raw);
  Serial.print("  G: "); Serial.print(g_raw);
  Serial.print("  B: "); Serial.print(b_raw);
  Serial.print("  C: "); Serial.println(c_raw);

  Serial.println("----- NORMALIZED (0-255) -----");
  Serial.print("Rn: "); Serial.print(r);
  Serial.print("  Gn: "); Serial.print(g);
  Serial.print("  Bn: "); Serial.println(b);

  String detected = detectColor(r, g, b, lux);
  Serial.print("Detected: ");
  Serial.println(detected);

  Serial.println("------------------------------\n");

  delay(150);
}

// ------------------------------------------------------
// ADVANCED COLOR DETECTION (Calibrated thresholds)
// ------------------------------------------------------
String detectColor(float r, float g, float b, float lux) {

  // ----- RED -----
  if (r > 120 && g < 80 && b < 80)
    return "Red";

  // ----- GREEN -----
  if (g > 100 && r < 80 && b < 100)
    return "Green";

  // ----- Add more colors after sending their values -----
  
  return "Unknown";
}

