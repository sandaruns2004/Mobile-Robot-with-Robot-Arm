// ============================================================================
// 🔴 FILE 5: color_sensor.h (TCS34725 RGB COLOR DETECTION)
// ============================================================================

#ifndef COLOR_SENSOR_H
#define COLOR_SENSOR_H

#include "config.h"
#include <Wire.h>

#define TCS34725_ADDR 0x29
#define TCS34725_ENABLE 0x00
#define TCS34725_ATIME 0x01
#define TCS34725_WTIME 0x03
#define TCS34725_CONTROL 0x0F
#define TCS34725_ID 0x12
#define TCS34725_CDATA 0x14
#define TCS34725_RDATA 0x16
#define TCS34725_GDATA 0x18
#define TCS34725_BDATA 0x1A

uint16_t color_r, color_g, color_b, color_c;
uint8_t color_calib_r = 0, color_calib_g = 0, color_calib_b = 0;

void color_sensor_init() {
  Wire.begin(SDA_PIN, SCL_PIN);
  delay(100);
  
  Wire.beginTransmission(TCS34725_ADDR);
  Wire.write(TCS34725_ENABLE);
  Wire.write(0x03);
  Wire.endTransmission();
  
  delay(100);
}

void color_read() {
  Wire.beginTransmission(TCS34725_ADDR);
  Wire.write(TCS34725_CDATA | 0x80);
  Wire.endTransmission();
  
  Wire.requestFrom(TCS34725_ADDR, 8);
  color_c = Wire.read() | (Wire.read() << 8);
  color_r = Wire.read() | (Wire.read() << 8);
  color_g = Wire.read() | (Wire.read() << 8);
  color_b = Wire.read() | (Wire.read() << 8);
}

void color_print() {
  Serial.print("RGB(");
  Serial.print(color_r);
  Serial.print(",");
  Serial.print(color_g);
  Serial.print(",");
  Serial.print(color_b);
  Serial.print(") Clear=");
  Serial.println(color_c);
}

String color_identify() {
  color_read();
  
  if (color_c < 30) return "NONE";
  
  // Normalize
  uint8_t r = (color_r * 255) / (color_c > 0 ? color_c : 1);
  uint8_t g = (color_g * 255) / (color_c > 0 ? color_c : 1);
  uint8_t b = (color_b * 255) / (color_c > 0 ? color_c : 1);
  
  // Determine color
  if (r > RED_THRESHOLD_R && g < RED_THRESHOLD_G && b < RED_THRESHOLD_B) {
    return "RED";
  } else if (r < GREEN_THRESHOLD_R && g > GREEN_THRESHOLD_G && b < GREEN_THRESHOLD_B) {
    return "GREEN";
  } else if (r < BLUE_THRESHOLD_R && g < BLUE_THRESHOLD_G && b > BLUE_THRESHOLD_B) {
    return "BLUE";
  } else if (r > 200 && g > 200 && b > 200) {
    return "WHITE";
  } else if (r < 50 && g < 50 && b < 50) {
    return "BLACK";
  } else {
    return "UNKNOWN";
  }
}

void color_test() {
  Serial.println("\n🧪 COLOR SENSOR TEST");
  for (int i = 0; i < 10; i++) {
    String col = color_identify();
    Serial.print("  Reading ");
    Serial.print(i + 1);
    Serial.print(": ");
    Serial.println(col);
    delay(500);
  }
  Serial.println("  ✓ Color test complete\n");
}

#endif
