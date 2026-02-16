#include <Wire.h>
#include "Adafruit_TCS34725.h"

#define LED_PIN 4   // LED pin for sensor illumination

// TCS34725 sensor
Adafruit_TCS34725 tcs = Adafruit_TCS34725(
  TCS34725_INTEGRATIONTIME_50MS,
  TCS34725_GAIN_4X
);

// Black & White references
uint16_t r_black=0, g_black=0, b_black=0;
uint16_t r_white=255, g_white=255, b_white=255;

// RGB min/max calibration
uint16_t r_red_min, r_red_max, g_red_min, g_red_max, b_red_min, b_red_max;
uint16_t r_green_min, r_green_max, g_green_min, g_green_max, b_green_min, b_green_max;
uint16_t r_blue_min, r_blue_max, g_blue_min, g_blue_max, b_blue_min, b_blue_max;

// Rolling average
float r_avg=0, g_avg=0, b_avg=0;
const float alpha = 0.2; // smoothing factor

void setup() {
  Serial.begin(115200);
  Wire.begin();

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH); // LED ON

  if (!tcs.begin()) {
    Serial.println("TCS34725 not found!");
    while(1);
  }
  Serial.println("TCS34725 READY");

  // --- Black calibration ---
  Serial.println("Place sensor over BLACK surface");
  delay(3000);
  calibrateBlack();

  // --- White calibration ---
  Serial.println("Place sensor over WHITE surface");
  delay(3000);
  calibrateWhite();

  // --- Red calibration ---
  Serial.println("Place sensor over RED surface");
  delay(3000);
  calibrateColor("RED", r_red_min, r_red_max, g_red_min, g_red_max, b_red_min, b_red_max);

  // --- Green calibration ---
  Serial.println("Place sensor over GREEN surface");
  delay(3000);
  calibrateColor("GREEN", r_green_min, r_green_max, g_green_min, g_green_max, b_green_min, b_green_max);

  // --- Blue calibration ---
  Serial.println("Place sensor over BLUE surface");
  delay(3000);
  calibrateColor("BLUE", r_blue_min, r_blue_max, g_blue_min, g_blue_max, b_blue_min, b_blue_max);

  Serial.println("Calibration complete!");
}

void loop() {
  uint16_t r, g, b, c;
  tcs.getRawData(&r, &g, &b, &c);

  // Subtract black and normalize to 0-255 using white reference
  float r_cal = constrain((float)(r - r_black) * 255.0 / (r_white - r_black), 0, 255);
  float g_cal = constrain((float)(g - g_black) * 255.0 / (g_white - g_black), 0, 255);
  float b_cal = constrain((float)(b - b_black) * 255.0 / (b_white - b_black), 0, 255);

  // Rolling average for smooth readings
  r_avg = r_avg*(1-alpha) + r_cal*alpha;
  g_avg = g_avg*(1-alpha) + g_cal*alpha;
  b_avg = b_avg*(1-alpha) + b_cal*alpha;

  String colorName = "UNKNOWN";

  if (isColorMatch(r_avg, g_avg, b_avg, r_red_min, r_red_max, g_red_min, g_red_max, b_red_min, b_red_max))
    colorName = "RED";
  else if (isColorMatch(r_avg, g_avg, b_avg, r_green_min, r_green_max, g_green_min, g_green_max, b_green_min, b_green_max))
    colorName = "GREEN";
  else if (isColorMatch(r_avg, g_avg, b_avg, r_blue_min, r_blue_max, g_blue_min, g_blue_max, b_blue_min, b_blue_max))
    colorName = "BLUE";

  Serial.print("R: "); Serial.print(r_avg,1);
  Serial.print("  G: "); Serial.print(g_avg,1);
  Serial.print("  B: "); Serial.print(b_avg,1);
  Serial.print("  Color: "); Serial.println(colorName);

  delay(100);
}

// ---------------- CALIBRATION FUNCTIONS ----------------

// Black calibration
void calibrateBlack() {
  uint16_t rSum=0, gSum=0, bSum=0;
  const int samples = 50;
  for(int i=0;i<samples;i++){
    uint16_t r,g,b,c;
    tcs.getRawData(&r,&g,&b,&c);
    rSum += r; gSum += g; bSum += b;
    delay(20);
  }
  r_black = rSum/samples;
  g_black = gSum/samples;
  b_black = bSum/samples;

  Serial.print("Black: R="); Serial.print(r_black);
  Serial.print(" G="); Serial.print(g_black);
  Serial.print(" B="); Serial.println(b_black);
}

// White calibration
void calibrateWhite() {
  uint16_t rSum=0, gSum=0, bSum=0;
  const int samples = 50;
  for(int i=0;i<samples;i++){
    uint16_t r,g,b,c;
    tcs.getRawData(&r,&g,&b,&c);
    rSum += r; gSum += g; bSum += b;
    delay(20);
  }
  r_white = rSum/samples;
  g_white = gSum/samples;
  b_white = bSum/samples;

  Serial.print("White: R="); Serial.print(r_white);
  Serial.print(" G="); Serial.print(g_white);
  Serial.print(" B="); Serial.println(b_white);
}

// Color calibration with min/max
void calibrateColor(String colorName, uint16_t &r_min, uint16_t &r_max,
                    uint16_t &g_min, uint16_t &g_max,
                    uint16_t &b_min, uint16_t &b_max) {

  uint16_t rTemp, gTemp, bTemp, c;
  const int samples = 50;

  r_min=65535; r_max=0;
  g_min=65535; g_max=0;
  b_min=65535; b_max=0;

  for(int i=0;i<samples;i++){
    tcs.getRawData(&rTemp, &gTemp, &bTemp, &c);
    rTemp = constrain((float)(rTemp - r_black) * 255.0 / (r_white - r_black), 0, 255);
    gTemp = constrain((float)(gTemp - g_black) * 255.0 / (g_white - g_black), 0, 255);
    bTemp = constrain((float)(bTemp - b_black) * 255.0 / (b_white - b_black), 0, 255);

    if(rTemp<r_min) r_min=rTemp; if(rTemp>r_max) r_max=rTemp;
    if(gTemp<g_min) g_min=gTemp; if(gTemp>g_max) g_max=gTemp;
    if(bTemp<b_min) b_min=bTemp; if(bTemp>b_max) b_max=bTemp;
    delay(20);
  }

  Serial.print(colorName); Serial.print(" min/max - R:"); Serial.print(r_min); Serial.print("/"); Serial.print(r_max);
  Serial.print(" G:"); Serial.print(g_min); Serial.print("/"); Serial.print(g_max);
  Serial.print(" B:"); Serial.print(b_min); Serial.print("/"); Serial.println(b_max);
}

// Check if a reading is inside min/max range
bool isColorMatch(float r, float g, float b,
                  uint16_t r_min, uint16_t r_max,
                  uint16_t g_min, uint16_t g_max,
                  uint16_t b_min, uint16_t b_max){
  return (r>=r_min && r<=r_max &&
          g>=g_min && g<=g_max &&
          b>=b_min && b<=b_max);
}
