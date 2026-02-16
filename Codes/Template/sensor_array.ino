
// read sensors into sensorRaw array
void readSensors() {
  for (int i = 0; i < 7; i++) {
    int v = analogRead(lineSensorPins[i]);
    // if necessary: add small smoothing
    sensorRaw[i] = v;
  }
}

// returns special value 999 when line lost; otherwise returns error in -3..+3
float getLineError() {
  float sumMapped = 0;
  float sumWeighted = 0;

  for (int i = 0; i < 7; i++) {
    float mapped = constrain(sensorRaw[i], WHITE_MIN, BLACK_MAX);
    // normalize using real sensor range
    float norm = (mapped - WHITE_MIN) / (BLACK_MAX - WHITE_MIN);
    norm = constrain(norm, 0, 1);
    // enhance contrast
    float intensity = pow(norm, 2.4) * MAP_BLACK;
    sumMapped += intensity;
    sumWeighted += intensity * weights[i];
  }

  Serial.print(sumMapped);
  Serial.print(" ");
  Serial.print(sumWeighted);
  Serial.print(" ");
  Serial.print(sumWeighted / sumMapped);
  Serial.print(" ");
  // Serial.println();

  if (sumMapped < LINE_LOST_THRESHOLD_SUM){
    return 999.0;
  }

  // Serial.print(sumWeighted / sumMapped);
  // Serial.println();
  return sumWeighted / sumMapped;
}


// -------------------- Follow line (PID) --------------------
void followLineStep() {
  float error = getLineError();

  // If error is NaN, reset everything
  if (isnan(error)) {
    error = 0;
    integral = 0;
    lastError = 0;
    derivativePrev = 0;
  }

  // -------------------------
  // Handle lost line
  // -------------------------
  // if (error == 999.0) {
  //   motorsForwardPWM(80, 80);  // slow straight search
  //   return;
  // }

  // -------------------------
  // PID calculations
  // -------------------------

  // Anti-windup for integral
  integral += error;
  integral = constrain(integral, -100, 100);

  // Smooth derivative
  float derivativeRaw = error - lastError;
  float derivative = derivativePrev * 0.3 + derivativeRaw * 0.7;
  derivativePrev = derivative;

  lastError = error;

  float correction = Kp * error + Ki * integral + Kd * derivative;
  
  // -------------------------
  // Ramp pitch boost
  // -------------------------
  float pitchBoost = 0;
  if (pitch > 10 || pitch < -10) {
    pitchBoost = 30;
  }


  // -------------------------
  // Motor power calculation
  // -------------------------
  float L = speedA - correction + pitchBoost;
  float R = speedB + correction + pitchBoost;

  // Prevent one wheel from hitting 0 while the other saturates
  if (L < 0) { R += -L; L = 0; }
  if (R < 0) { L += -R; R = 0; }

  int leftPWM  = constrain(L, 0, PWM_MAX);
  int rightPWM = constrain(R, 0, PWM_MAX);

  Serial.print("error");
  Serial.print(" ");
  Serial.print(error);
  Serial.print(" ");
  Serial.print("integral");
  Serial.print(" ");
  Serial.print(integral);
  Serial.print(" ");
  Serial.print("derivativeRaw");
  Serial.print(" ");
  Serial.print(derivativeRaw);
  Serial.print(" ");
  Serial.print("derivative");
  Serial.print(" ");
  Serial.print(derivative);
  Serial.print(" ");
  Serial.print("correction");
  Serial.print(" ");
  Serial.print(correction);
  Serial.print(" ");
  Serial.print("leftPWM");
  Serial.print(" ");
  Serial.print(leftPWM);
  Serial.print(" ");
  Serial.print("rightPWM");
  Serial.print(" ");
  Serial.print(rightPWM);
  Serial.print(" ");
  Serial.println();

  // motorsForwardPWM(leftPWM, rightPWM);
}
