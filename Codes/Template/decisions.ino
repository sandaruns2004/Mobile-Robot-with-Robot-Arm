float getIntensity(int i) {
  const float WHITE_MIN = 250;
  const float BLACK_MAX = 3000;
  const float gamma = 2.4;

  float raw = sensorRaw[i];
  raw = constrain(raw, WHITE_MIN, BLACK_MAX);

  float norm = (raw - WHITE_MIN) / (BLACK_MAX - WHITE_MIN);
  norm = constrain(norm, 0, 1);

  return pow(norm, gamma) * 255;   // same as getLineError()
}


// -------------------- Decision detectors --------------------
bool isDeadEnd() {
  for (int i = 0; i < 7; i++) {
    if (getIntensity(i) > 40) return false;   // at least a little black
  }
  return true;  // all sensors white -> dead end
}

bool isLeft90Turn() {
  return (getIntensity(0) > 160 && getIntensity(1) > 120 && getIntensity(3) < 40);
}

bool isRight90Turn() {
  return (getIntensity(6) > 160 && getIntensity(5) > 120 && getIntensity(3) < 40);
}

bool isTJunction() {
  return (getIntensity(0) > 150 && getIntensity(3) > 150 && getIntensity(6) > 150);
}

bool isLineLost() {
  float e = getLineError();
  return (e == 999.0);
}

bool isDashedShortLoss() {
  if (!isLineLost()) {
    lostStartMillis = 0;
    return false;
  }
  if (lostStartMillis == 0) lostStartMillis = millis();
  return (millis() - lostStartMillis < DASHED_MAX_MS);
}



// -------------------- Actions / Handlers --------------------
void handleDeadEnd() {
  // reverse a little, then rotate 180 using yaw
  robotState = REVERSE_BACK;
  actionStartMillis = millis();
}

void startTurnLeft90() {
  robotState = TURN_LEFT;
  setTargetYawRelative(-90.0);
  actionStartMillis = millis();
}

void startTurnRight90() {
  robotState = TURN_RIGHT;
  setTargetYawRelative(90.0);
  actionStartMillis = millis();
}

void startUTurn() {
  robotState = U_TURN;
  setTargetYawRelative(180.0);
  actionStartMillis = millis();
}