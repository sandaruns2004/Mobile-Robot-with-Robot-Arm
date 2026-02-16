// -------------------- Sensor reads --------------------
void readSensors() {
  for (int i = 0; i < 7; i++) {
    int v = analogRead(lineSensorPins[i]);
    sensorRaw[i] = v;
    Serial.print(v);
    Serial.print(" ");
  }
  Serial.println();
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
    Serial.print(" norm "); Serial.print(norm, 3);
    Serial.print(" intensity "); Serial.print(intensity, 3);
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

// -------------------- Follow line (PID) --------------------
void followLineStep() {
  float error = getLineError();

  // If lost line, reset PID and perform gentle search forward
  if (error == 999.0) {
    integral = 0;
    lastError = 0;
    derivativePrev = 0;
    // gentle forward to search for line
    motorsBackwardPWM(150,150);
    return;
  }

  // Safety: if something weird (NaN/Inf) still appears, reset everything
  if (!isfinite(error) || isnan(error)) {
    error = 0;
    integral = 0;
    lastError = 0;
    derivativePrev = 0;
  }

  // PID
  integral += error;
  integral = constrain(integral, -50.0, 50.0);

  float derivativeRaw = error - lastError;
  float derivative = derivativePrev * 0.3 + derivativeRaw * 0.7;
  derivativePrev = derivative;
  lastError = error;

  float correction = Kp * error + Ki * integral + Kd * derivative;

  float pitchBoost = 0;
  if (pitch > 10 || pitch < -10) {
    pitchBoost = 30;
  }

  float L = speedA + correction + pitchBoost;
  float R = speedB - correction + pitchBoost;

  if (L < 0) { R += -L; L = 0; }
  if (R < 0) { L += -R; R = 0; }

  int leftPWM  = constrain((int)round(L), 0, PWM_MAX);
  int rightPWM = constrain((int)round(R), 0, PWM_MAX);

  // Debug
  // Serial.print("err "); Serial.print(error, 3);
  // Serial.print(" int "); Serial.print(integral, 3);
  // Serial.print(" dRaw "); Serial.print(derivativeRaw, 3);
  // Serial.print(" d "); Serial.print(derivative, 3);
  // Serial.print(" corr "); Serial.print(correction, 3);
  // Serial.print(" L "); Serial.print(leftPWM);
  // Serial.print(" R "); Serial.print(rightPWM);
  // Serial.println();

  motorsForwardPWM(leftPWM, rightPWM);
}

// -------------------- Left-Hand Rule Functions --------------------
bool isJunction() {
  int blacks=0;
  for(int i=0;i<7;i++) if(digitalSensor[i]) blacks++;
  return (blacks>=3);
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

int detectDashedLine(){
  Serial.print("detectDashedLine");
  return 4;
}