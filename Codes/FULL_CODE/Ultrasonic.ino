long readUltrasonic(int trigPin, int echoPin) {
  // Make sure trigger is low
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);

  // Trigger HIGH pulse (10µs)
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  // Measure echo pulse width
  long duration = pulseIn(echoPin, HIGH, 30000); // timeout 30ms

  // Convert to distance (cm)
  long distance = duration * 0.0343 / 2;

  // If timeout → return -1
  if (duration == 0) return -1;

  return distance;
}

void getdistances(){
  leftultra = readUltrasonic(TRIG1, ECHO1);
  rightultra = readUltrasonic(TRIG3, ECHO3);
  middleultra = readUltrasonic(TRIG2, ECHO2);

  // --- Fail safe for invalid zero readings ---
  if (leftultra < 0) leftultra = 300;
  if (rightultra < 0) rightultra = 300;
  if (middleultra < 0) middleultra = 300;

  // if (middleultra < 20) {  // very close → strong slow
  //   speedA = 70;
  //   speedB = 70;
  // }
  // else if (middleultra < 35) { // medium slow
  //   speedA = 120;
  //   speedB = 120;
  // }

  // if (leftultra < 25) {
  //   // The closer the obstacle → stronger turning
  //   speedB -= map(speedA, 5, 25, 80, 20);
  //   if (speedB < 40) speedB = 40;
  // }

  // if (speedB < 25) {
  //   speedA -= map(speedB, 5, 25, 80, 20);
  //   if (speedA < 40) speedA = 40;
  // }

  // speedA = constrain(speedA, 0, PWM_MAX);
  // speedB = constrain(speedB, 0, PWM_MAX);

  // // motorsForwardPWM(speedB, speedA);

  // Serial.print("L="); Serial.print(leftultra); 
  // Serial.print("  M="); Serial.print(middleultra);
  // Serial.print("  R="); Serial.print(rightultra);Serial.println();
  // Serial.print("  |  Motor A="); Serial.print(speedA);
  // Serial.print("  Motor B="); Serial.println(speedB);

  delay(200);
}

void wallFollowControl() {

  float diff = leftultra - rightultra;
  float TH = 12.0;  // threshold

  // --- 90° TURNS (from ultrasonic) ---
  if (diff > TH) {
    robostate = TURN_LEFT;
    return;
  }
  if (diff < -TH) {
    robostate = TURN_RIGHT;
    return;
  }

  // --- Straight but biased ---
  if (diff > 2) {
    // Wall closer on right → steer left
    motorsForwardPWM(speedB, speedA * 0.6);
  }
  else if (diff < -2) {
    // Wall closer on left → steer right
    motorsForwardPWM(speedB * 0.6, speedA);
  }
  else {
    motorsForwardPWM(speedB * 0.8,speedA * 0.8);
  }

  // If line reappears → exit
  if (digitalSum < 7) {
    robostate = FOLLOW_LINE;
  }
}

bool shouldEnterWallFollow() {
  // If line is lost completely
  if (digitalSum == 7) return true;

  // If ultrasonic pattern indicates wall-driving area
  float diffLR = leftultra - rightultra;
  if (leftultra < 12.0 && rightultra < 12.0) return true;

  return false;
}

void centerBetweenWalls() {

  // Difference between left and right walls
  float error = leftultra - rightultra;

  // Tuning value for stability
  float Kp = 2;   // between 1.8 and 3.0 works best in maze

  // Apply proportional control
  int correction = Kp * error;


  // Base speeds come from ultrasonic front distance logic
  int leftMotorSpeed  = SpLeft - correction;
  int rightMotorSpeed = SpRight + correction;

  // Safety limits (avoid motor stall)
  leftMotorSpeed  = constrain(leftMotorSpeed, 60, 150);
  rightMotorSpeed = constrain(rightMotorSpeed, 60, 150);

  // Debug: print all key valuesz
  Serial.print("LeftUltra: "); Serial.print(leftultra);
  Serial.print("CentraUltra: "); Serial.print(middleultra);
  Serial.print("  RightUltra: "); Serial.print(rightultra);
  Serial.print("  Error: "); Serial.print(error);
  Serial.print("  Correction: "); Serial.print(correction);
  Serial.print("  LeftSpeed: "); Serial.print(leftMotorSpeed);
  Serial.print("  RightSpeed: "); Serial.println(rightMotorSpeed);

  motorsForwardPWM(leftMotorSpeed, rightMotorSpeed);
}