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
  long lefftultra = readUltrasonic(TRIG1, ECHO1);
  long rightultra = readUltrasonic(TRIG3, ECHO3);
  long middleultra = readUltrasonic(TRIG2, ECHO2);

  // --- Fail safe for invalid zero readings ---
  if (lefftultra < 0) lefftultra = 300;
  if (rightultra < 0) rightultra = 300;
  if (middleultra < 0) middleultra = 300;

  if (middleultra < 20) {  // very close → strong slow
    speedA = 70;
    speedB = 70;
  }
  else if (middleultra < 35) { // medium slow
    speedA = 120;
    speedB = 120;
  }

  if (lefftultra < 25) {
    // The closer the obstacle → stronger turning
    speedB -= map(speedA, 5, 25, 80, 20);
    if (speedB < 40) speedB = 40;
  }

  if (speedB < 25) {
    speedA -= map(speedB, 5, 25, 80, 20);
    if (speedA < 40) speedA = 40;
  }

  speedA = constrain(speedA, 0, PWM_MAX);
  speedB = constrain(speedB, 0, PWM_MAX);

  // motorsForwardPWM(speedB, speedA);

  Serial.print("L="); Serial.print(lefftultra); 
  Serial.print("  M="); Serial.print(middleultra);
  Serial.print("  R="); Serial.print(rightultra);
  Serial.print("  |  Motor A="); Serial.print(speedA);
  Serial.print("  Motor B="); Serial.println(speedB);

  delay(200);
}