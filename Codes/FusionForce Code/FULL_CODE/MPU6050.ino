// -------------------- MPU + angle computation --------------------
void updateMPU() {
  unsigned long nowMicros = micros();
  float dt = (nowMicros - lastMicros) / 1000000.0;
  if (dt <= 0) dt = 0.001;
  lastMicros = nowMicros;

  mpu.update();
  float accPitch = mpu.getAccAngleX();
  float accRoll  = mpu.getAccAngleY();
  float gyroPitchRate = mpu.getGyroX();
  float gyroRollRate  = mpu.getGyroY();
  float gyroYawRate   = mpu.getGyroZ();

  pitch = alpha * (pitch + gyroPitchRate * dt) + (1 - alpha) * accPitch;
  roll  = alpha * (roll  + gyroRollRate  * dt) + (1 - alpha) * accRoll;
  yaw   = yaw + gyroYawRate * dt;

  // normalize yaw to -180..180
  if (yaw > 180) yaw -= 360;
  if (yaw < -180) yaw += 360;
}

// normalize angle to -180..180
float normalizeAngle(float a) {
  while (a > 180) a -= 360;
  while (a < -180) a += 360;
  return a;
}

// // helper to compute smallest signed angle difference (target - current) — kept for legacy
// float angleDiff(float target, float current) {
//   float diff = target - current;
//   while (diff > 180) diff -= 360;
//   while (diff < -180) diff += 360;
//   return diff;
// }

// // set a yaw target relative to current (legacy)
// void setTargetYawRelative(float deltaDeg) {
//   targetYaw = yaw + deltaDeg;
//   if (targetYaw > 180) targetYaw -= 360;
//   if (targetYaw < -180) targetYaw += 360;
// }