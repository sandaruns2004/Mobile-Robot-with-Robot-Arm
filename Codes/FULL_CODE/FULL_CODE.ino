#include <Wire.h>
#include <MPU6050_light.h>
#include "Adafruit_TCS34725.h"
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>


#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
#define OLED_ADDR 0x3C   // 0x3C is the most common I2C address
#define TX2 44
#define RX2 43

// Create display object
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);


// -------------------- Line Sensors --------------------
const int lineSensorPins[7] = {1,2,3,4,5,6,7};

String incoming = "";

// -------------------- Motors & PWM (ESP32) --------------------
const int motorAIN1 = 15;
const int motorAIN2 = 16;
const int motorPWMA  = 17;
const int motorBIN1 = 18;
const int motorBIN2 = 19;
const int motorPWMB  = 20;

const int pwmChannelA = 0;
const int pwmChannelB = 1;
const int pwmFreq = 5000;
const int pwmResolution = 8; // 0-255

// -------------------- MPU6050 --------------------
#define SDA_PIN 8
#define SCL_PIN 9
MPU6050 mpu(Wire);
float alpha = 0.95;
unsigned long lastMicros = 0;
float pitch=0, roll=0, yaw=0;
float targetYaw=0, yawTolerance=4.0;

// -------------------- Ultrasonic --------------------
#define TRIG1 10
#define ECHO1 46
#define TRIG2 11
#define ECHO2 12
#define TRIG3 13
#define ECHO3 14

long leftultra = 0;
long rightultra = 0;
long middleultra = 0;

int SpLeft = 135;
int SpRight = 135;

const int robotWidth = 21;    
const int wallDistance = 35;        
const int sideThreshold = 10;        
const int frontThreshold = 9;      
const int exitThreshold = 30;        

// -------------------- PID for line following --------------------
float Kp=20.0, Ki=0.001, Kd=13.0;
float integral=0, lastError=0, derivativePrev=0;
float weights[7]= {5,3,1,0,-1,-3,-5};
int sensorRaw[7];
bool digitalSensor[7];
int digitalSum = 0;

const int ADC_MAX = 4095;
const int MAP_BLACK = 255;
const int WHITE_MIN=250, BLACK_MAX=3000;
const float LINE_LOST_THRESHOLD_SUM = 0.001;
const int DIGITAL_BLACK_THRESHOLD = 600;
const int PWM_MAX = 200;
const int MIN_MOTOR_WHEN_MOVING=40;
bool dashedLineLost = false;
unsigned long dashedLostTime = 0;
const unsigned long DASH_GAP_MAX = 120; // ms allowed gap (tune)

// -------------------- Color Sensor --------------------
// Adafruit_TCS34725 tcs = Adafruit_TCS34725(TCS34725_INTEGRATIONTIME_50MS, TCS34725_GAIN_4X);

// -------------------- Robot States --------------------

enum Robot_State {
  START,
  TASK_1_LINE_FOLLOW,
  HANDLE_JUNCTION,
  FOLLOW_LINE,
  WALL_FOLLOW,

  TASK_1_PICK_BOX,
  CIRCULAR_CHAMBER_NAVIGATION,
  TASK_1_FIND_DROPZONE,
  TASK_1_DROP_BOX,
  TASK_1_RETURN_TO_LINE,

  TURN_LEFT,
  TURN_RIGHT,
  U_TURN,
  STOPPED,

  TASK_2,

  TASK_3_MOVE_CENTER,
  TASK_3_TURN_RIGHT_90,
  TASK_3_TURN_INTO_BRANCH,
  TASK_3_SEARCH_BALL,
  TASK_3_PICK_BALL,
  TASK_3_U_TURN,
  TASK_3_RETURN_TO_PATH,
  TASK_3_TURN_OUT_OF_BRANCH,
  TASK_3_EXIT,

  TASK_4,
  TASK_5,
  END
};

Robot_State robostate = START;
unsigned long actionStartMillis = 0;

// Box memory
bool gotRed = false;
bool gotBlue = false;
int carryingBox = 0; // 0=NONE, 1=RED, 2=BLUE

const int RED_COLOR = 1;
const int BLUE_COLOR = 2;
const int RED_ZONE = 1;
const int BLUE_ZONE = 2;

// Timer for dashed line detection
unsigned long dashStart = 0;
const unsigned long DASH_THRESHOLD = 150; // ms, tune as needed

enum TurnType { RIGHT_TURN, LEFT_TURN };

TurnType turnPattern[6] = {
    RIGHT_TURN,  // BRANCH 1
    LEFT_TURN,   // BRANCH 2
    RIGHT_TURN,  // BRANCH 3
    LEFT_TURN,   // BRANCH 4
    RIGHT_TURN,  // BRANCH 5
    RIGHT_TURN   // EXIT TURN
};

int turnIndex = 0;

// -------------------- Motor base speed --------------------
int baseSpeedA=150, baseSpeedB=150;
int speedA=baseSpeedA, speedB=baseSpeedB;

// -------------------- Setup --------------------
void setup() {
  Serial.begin(115200);
  Serial2.begin(115200, SERIAL_8N1, RX2, TX2);
  Serial.println("ESP1 ready");
  delay(2000);

  

  // sensors
  for (int i = 0; i < 7; i++) {
    pinMode(lineSensorPins[i], INPUT);
  }

  // motors direction pins
  pinMode(motorAIN1, OUTPUT);
  pinMode(motorAIN2, OUTPUT);
  pinMode(motorBIN1, OUTPUT);
  pinMode(motorBIN2, OUTPUT);

  // PWM setup for ESP32
  ledcAttachChannel(motorPWMA, pwmFreq, pwmResolution, pwmChannelA);
  ledcAttachChannel(motorPWMB, pwmFreq, pwmResolution, pwmChannelB);

  // Set pin modes for ultrasonics (if used later)
  pinMode(TRIG1, OUTPUT);
  pinMode(ECHO1, INPUT);

  pinMode(TRIG2, OUTPUT);
  pinMode(ECHO2, INPUT);

  pinMode(TRIG3, OUTPUT);
  pinMode(ECHO3, INPUT);

  ledcWrite(pwmChannelA, 0);
  ledcWrite(pwmChannelB, 0);

  // MPU
  Wire.begin(SDA_PIN,SCL_PIN);
  Wire.setClock(400000);
  while(mpu.begin()!=0) { Serial.println("MPU6050 not found!"); delay(1000); }
  Serial.println("MPU6050 ready");
  mpu.calcOffsets();
  mpu.update();
  pitch = mpu.getAccAngleX();
  roll = mpu.getAccAngleY();
  yaw = 0;
  lastMicros = micros();

  // Initialize display
  if(!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.println("SSD1306 init failed!");
    while(true);
  }

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  display.setTextSize(2);
  display.setCursor(0,0);
  display.println("Xbotics");

  display.setTextSize(1);
  display.setCursor(0, 24);
  display.println("Fusion Force");

  display.display();
  delay(1500);

  // Color sensor
  // if(!tcs.begin()){ Serial.println("TCS34725 NOT FOUND!"); while(1); }
  // Serial.println("TCS34725 Ready");
}

// -------------------- Main loop (non-blocking) --------------------
void loop() {
  unsigned long now = millis();

  // --- Update MPU ---
  updateMPU();

  // --- Read line sensors ---
  readSensors();
  mapDigitalSensors();
  followLineStep();

  // --- SAFETY CHECK: Stop if obstacle too close ---
// --- SAFETY STOP + SEND TO OTHER ESP ---
  if (middleultra <= 12) {
    motorsStop();
    delay(1000);

    return;  // stop all other processing
  }
  
  if (Serial2.available()) {
    String r = Serial2.readString();   // read any incoming data
    Serial2.println("HELLO");    
  }      // send reply after reading
  



  if(roll<9){
    baseSpeedA += 30;
    baseSpeedB += 30;
  }else{
    baseSpeedA = 150;
    baseSpeedB = 150;
  }

  // Serial.print(roll);
  // Serial.println();

  // --- Color detection ---
  // read_color();

  // --- Read ultrasonic distances and adjust speed ---
  // getdistances();

  // handle_states();
  // motorsForwardPWM(baseSpeedA, baseSpeedB);


}


