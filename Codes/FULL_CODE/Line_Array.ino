void readSensors() {
  
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  display.setTextSize(2);   // larger text
  display.setCursor(0,0);
  display.println("Sensors");

  display.setTextSize(1);   // medium size for values

  int x = 0;
  int y = 20;

  for (int i = 0; i < 7; i++) {
    int v = analogRead(lineSensorPins[i]);
    sensorRaw[i] = v;

    display.setCursor(x, y);
    display.print("S");
    display.print(i + 1);   // show S1 instead of S0
    display.print(":");
    display.print(v);

    // 2 columns layout
    if (x == 0) {
      x = 64;          // move to right column
    } else {
      x = 0;           // back to left column
      y += 12;         // move down to next row
    }
  }

  display.display();
}



// threshold raw sensors into boolean black/white
void mapDigitalSensors() {
  digitalSum = 0;
  for (int i = 0; i < 7; i++) {
    digitalSensor[i] = (sensorRaw[i] >= DIGITAL_BLACK_THRESHOLD);
    // Serial.print(digitalSensor[i] ? 1 : 0);
    // Serial.print(" ");
    if (digitalSensor[i]) digitalSum++;
  }
  // Serial.println();
}


// returns special value 999 when line lost; otherwise returns error in -3..+3
float getLineError() {
  float sumMapped = 0;
  float sumWeighted = 0;

  for (int i = 0; i < 7; i++) {

    float mapped = constrain(sensorRaw[i], WHITE_MIN, BLACK_MAX);
    float norm = (mapped - WHITE_MIN) / float(BLACK_MAX - WHITE_MIN);
    norm = constrain(norm, 0.0, 1.0);

    float intensity = pow(norm, 3) * MAP_BLACK;
    // Serial.print(" norm "); Serial.print(norm, 3);
    // Serial.print(" intensity "); Serial.print(intensity, 3);
    sumMapped += intensity;
    sumWeighted += intensity * weights[i];
  }

  // Serial.print("sumMapped "); Serial.print(sumMapped, 3);
  // Serial.print(" err "); Serial.print(sumWeighted/sumMapped, 3);
  // Serial.println();


  if (sumMapped < LINE_LOST_THRESHOLD_SUM) {
    return 999.0;
  }

  return sumWeighted / sumMapped;
}

//--------------------. motors slow turning -----------
void motorsTurnLeftSlow() {
    int left = 0;
    int right = MIN_MOTOR_WHEN_MOVING + 10; // small boost
    motorsForwardPWM(left, right);
}

void motorsTurnRightSlow() {
    int left = MIN_MOTOR_WHEN_MOVING + 10; // small boost
    int right = 0;
    motorsForwardPWM(left, right);
}


// -------------------- Follow line (PID) --------------------
void followLineStep() {
  float error = getLineError();

  // If lost line, reset PID and perform gentle search forward
  if (error == 999.0) {
    integral = 0;
    lastError = 0;
    derivativePrev = 0;

    // 1) HARD STOP
    motorsStop();
    delay(120);

    // 2) REVERSE SMALL DISTANCE
    motorsBackwardPWM(MIN_MOTOR_WHEN_MOVING, MIN_MOTOR_WHEN_MOVING);
    delay(200); // tune 150–300 ms depending on speed
    motorsStop();
    delay(80);

    // 3) LEFT SWEEP (~60–70° pivot)
    motorsTurnLeftSlow();  
    delay(350);
    motorsStop();
    delay(30);
    if (getLineError() != 999.0) return;

    // 4) CENTER
    motorsForwardPWM(MIN_MOTOR_WHEN_MOVING, MIN_MOTOR_WHEN_MOVING);
    delay(180);
    motorsStop();
    delay(30);

    // 5) RIGHT SWEEP (~60–70° pivot)
    motorsTurnRightSlow();
    delay(350);
    motorsStop();
    delay(30);
    if (getLineError() != 999.0) return;

    // 6) CENTER AGAIN
    motorsForwardPWM(MIN_MOTOR_WHEN_MOVING, MIN_MOTOR_WHEN_MOVING);
    delay(180);
    motorsStop();
    delay(30);

    // 7) SLIGHT FORWARD TRY
    motorsForwardPWM(MIN_MOTOR_WHEN_MOVING, MIN_MOTOR_WHEN_MOVING);
    delay(200);
    motorsStop();

    return;
  }

  // ---------------- SAFETY CHECK ----------------
  if (!isfinite(error) || isnan(error)) {
    error = 0;
    integral = 0;
    lastError = 0;
    derivativePrev = 0;
  }

  // ---------------- PID ----------------
  integral += error;
  integral = constrain(integral, -20, 20);   // smoother integral limit

  float derivativeRaw = error - lastError;
  float derivative = derivativePrev * 0.5 + derivativeRaw * 0.5;
  lastError = error;
  derivativePrev = derivative;

  float correction = 10 * error + 0.001 * integral + 13.0 * derivative;

  float L = speedA + correction;
  float R = speedB - correction;

  // ------------ FIX NEGATIVE VALUES FIRST -------------
  if (L < 0) { R += -L; L = 0; }
  if (R < 0) { L += -R; R = 0; }

  // ------------ THEN PREVENT MOTOR STALL -------------
  if (L > 0) L = (L > MIN_MOTOR_WHEN_MOVING) ? L : MIN_MOTOR_WHEN_MOVING;
  if (R > 0) R = (R > MIN_MOTOR_WHEN_MOVING) ? R : MIN_MOTOR_WHEN_MOVING;


  int leftPWM  = constrain((int)L, 0, PWM_MAX);
  int rightPWM = constrain((int)R, 0, PWM_MAX);

  // ---------------- DEBUG ----------------
  Serial.print("err "); Serial.print(error, 3);
  Serial.print(" int "); Serial.print(integral, 3);
  Serial.print(" d "); Serial.print(derivative, 3);
  Serial.print(" corr "); Serial.print(correction, 3);
  Serial.print(" L "); Serial.print(leftPWM);
  Serial.print(" R "); Serial.println(rightPWM);
  
  // if (middleultra <= 12){
  //   motorsStop();
  // }
  // else{
  //   motorsForwardPWM(leftPWM, rightPWM);
  // }
  motorsForwardPWM(leftPWM, rightPWM);
}

// -------------------- Left-Hand Rule Functions --------------------
bool isJunction() {
  int blacks=0;
  for(int i=0;i<7;i++) if(digitalSensor[i]) blacks++;
  return (blacks>=4);
}

void handleLeftHandRule() {
  readSensors(); mapDigitalSensors();
  bool left  = (digitalSensor[0] || digitalSensor[1]);
  bool straight = digitalSensor[3];
  bool right = (digitalSensor[5] || digitalSensor[6]);

  if(left) { Serial.println("LHR → LEFT"); doLeftTurn_MPU(); return; }
  if(straight) { Serial.println("LHR → STRAIGHT"); return; }
  if(right) { Serial.println("LHR → RIGHT"); doRightTurn_MPU(); return; }

  Serial.println("LHR → DEAD END (U-TURN)"); doUTurn_MPU();
}

int detectDashedLine() {

  int blackCount = 0;
  for (int i=0; i<7; i++) {
    if(sensorRaw[i] >= DIGITAL_BLACK_THRESHOLD)
      blackCount++;
  }

  // Case 1: Sensors see black → reset and return DETECTED
  if (blackCount > 0) {
    dashedLineLost = false;
    return 1;
  }

  // Case 2: No black detected → check if it's a small gap
  if (!dashedLineLost) {
    dashedLineLost = true;
    dashedLostTime = millis();
    return 2; // small gap just started
  }

  // If still no line, but gap time within allowed limit → still dashed
  if (millis() - dashedLostTime < DASH_GAP_MAX) {
    return 2; // treat as gap in dashed line
  }

  // Too long → not dashed line anymore
  dashedLineLost = false;
  return 0;
}


void stop() {
  if (middleultra <= 12) {
    
    // 1. Stop motors
    motorsStop();
    // delay(300);

    // 2. TURN OFF EVERYTHING ELSE
    // powerOffAll();
    // delay(300);

    // 3. MOVE ARM WITH FULL POWER
    // Box1pick();

    // 4. After arm done → turn things back on
    // powerOnAll();
  }
  else {
    motorsForwardPWM(160,160);
  }
}