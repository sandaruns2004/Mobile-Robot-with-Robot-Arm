// -------------------- Junction detection (digital sensors) --------------------
bool detectLeftTurn() {
  // left cluster black, right cluster white, center likely white
  return (digitalSensor[0] && digitalSensor[1] && !digitalSensor[5] && !digitalSensor[6]);
}

bool detectRightTurn() {
  return (digitalSensor[5] && digitalSensor[6] && !digitalSensor[0] && !digitalSensor[1]);
}

bool detectTJunction() {
  bool left = (digitalSensor[0] || digitalSensor[1]);
  bool right = (digitalSensor[5] || digitalSensor[6]);
  bool center = digitalSensor[3];
  return (left && right && center);
}

bool detectDeadEnd() {
  for (int i = 0; i < 7; i++) {
    if (digitalSensor[i]) return false;
  }
  return true;
}


// -------------------- MPU-assisted turn functions --------------------
void doLeftTurn_MPU() {
  float startYaw = normalizeAngle(yaw);
  float target = normalizeAngle(startYaw - 90.0);

  // start turn
  motorsTurnLeftInPlace(150);

  // loop until yaw target reached
  while (true) {
    updateMPU();
    float diff = normalizeAngle(target - yaw);
    if (abs(diff) <= yawTolerance) break;
    delay(5);
  }

  motorsStop();
  delay(50);

  // move forward until center sensor detects the line again (stabilize on new segment)
  unsigned long t0 = millis();
  while (!digitalSensor[3] && millis() - t0 < 1000) {
    readSensors(); mapDigitalSensors();
    motorsForwardPWM(120, 120);
    updateMPU();
    delay(5);
  }
  motorsStop();
}

void doRightTurn_MPU() {
  float startYaw = normalizeAngle(yaw);
  float target = normalizeAngle(startYaw + 90.0);

  motorsTurnRightInPlace(150);

  while (true) {
    updateMPU();
    float diff = normalizeAngle(target - yaw);
    if (abs(diff) <= yawTolerance) break;
    delay(5);
  }

  motorsStop();
  delay(50);

  unsigned long t0 = millis();
  while (!digitalSensor[3] && millis() - t0 < 1000) {
    readSensors(); mapDigitalSensors();
    motorsForwardPWM(120, 120);
    updateMPU();
    delay(5);
  }
  motorsStop();
}

void doUTurn_MPU() {
  float startYaw = normalizeAngle(yaw);
  float target = normalizeAngle(startYaw + 180.0);

  // prefer left-turning U-turn for consistency
  motorsTurnLeftInPlace(160);

  while (true) {
    updateMPU();
    float diff = normalizeAngle(target - yaw);
    if (abs(diff) <= yawTolerance + 1.0) break;
    delay(5);
  }

  motorsStop();
  delay(80);

  unsigned long t0 = millis();
  while (!digitalSensor[3] && millis() - t0 < 1200) {
    readSensors(); mapDigitalSensors();
    motorsForwardPWM(120, 120);
    updateMPU();
    delay(5);
  }
  motorsStop();
}

// T-junction handler chooses straight if available, else left -> right
void handleTJunction_MPU() {
  // Refresh sensors
  readSensors(); mapDigitalSensors();

  // If center exists, prefer straight (just continue PID)
  if (digitalSensor[3]) {
    // Small forward step to clear junction area and let PID continue
    motorsForwardPWM(120, 120);
    delay(100);
    motorsStop();
    return;
  }

  // otherwise prefer left then right
  if (digitalSensor[0] || digitalSensor[1]) {
    doLeftTurn_MPU();
  } else if (digitalSensor[5] || digitalSensor[6]) {
    doRightTurn_MPU();
  } else {
    // Fallback: small forward step then re-evaluate
    motorsForwardPWM(100, 100);
    delay(120);
    motorsStop();
  }
}
