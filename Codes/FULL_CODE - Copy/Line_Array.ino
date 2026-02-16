// -------------------- Sensor reads --------------------
void readSensors() {
  for (int i = 0; i < 7; i++) {
    int v = analogRead(lineSensorPins[i]);
    sensorRaw[i] = v;
  }
}

// threshold raw sensors into boolean black/white
void mapDigitalSensors() {
  for (int i = 0; i < 7; i++) {
    digitalSensor[i] = (sensorRaw[i] >= DIGITAL_BLACK_THRESHOLD);
  }
}

// returns special value 999 when line lost; otherwise returns error in -3..+3
float getLineError() {
  float sumMapped = 0;
  float sumWeighted = 0;

  for (int i = 0; i < 7; i++) {
    float mapped = constrain(sensorRaw[i], WHITE_MIN, BLACK_MAX);
    float norm = (mapped - WHITE_MIN) / float(BLACK_MAX - WHITE_MIN);
    norm = constrain(norm, 0.0, 1.0);
    float intensity = pow(norm, 2.4) * MAP_BLACK;
    sumMapped += intensity;
    sumWeighted += intensity * weights[i];
  }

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
    motorsForwardPWM(80, 80);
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

  float L = speedA - correction + pitchBoost;
  float R = speedB + correction + pitchBoost;

  if (L < 0) { R += -L; L = 0; }
  if (R < 0) { L += -R; R = 0; }

  int leftPWM  = constrain((int)round(L), 0, PWM_MAX);
  int rightPWM = constrain((int)round(R), 0, PWM_MAX);

  // Debug
  Serial.print("err "); Serial.print(error, 3);
  Serial.print(" int "); Serial.print(integral, 3);
  Serial.print(" dRaw "); Serial.print(derivativeRaw, 3);
  Serial.print(" d "); Serial.print(derivative, 3);
  Serial.print(" corr "); Serial.print(correction, 3);
  Serial.print(" L "); Serial.print(leftPWM);
  Serial.print(" R "); Serial.print(rightPWM);
  Serial.println();

  motorsForwardPWM(leftPWM, rightPWM);
}

void follow_line(){
  // Junction and turn logic (MPU-assisted)
  if (detectDeadEnd()) {
    Serial.println("Detected Dead End -> U-Turn");
    doUTurn_MPU();
    return;
  }

  if (detectTJunction()) {
    Serial.println("Detected T-Junction");
    handleTJunction_MPU();
    return;
  }

  if (detectLeftTurn()) {
    Serial.println("Detected 90° Left");
    doLeftTurn_MPU();
    return;
  }

  if (detectRightTurn()) {
    Serial.println("Detected 90° Right");
    doRightTurn_MPU();
    return;
  }

  followLineStep();
}
