// -------------------- MPU-Assisted Turns --------------------
void doLeftTurn_MPU() {
  float target = normalizeAngle(yaw+92.0);
  motorsTurnLeftInPlace(170);
  while(abs(normalizeAngle(target-yaw))>yawTolerance){
    updateMPU(); 
    delay(5);
  }
  motorsStop(); delay(50);

  unsigned long t0=millis();

  while(!digitalSensor[3] && millis()-t0<1000){
    readSensors(); 
    mapDigitalSensors(); 
    motorsForwardPWM(120,120); 
    updateMPU(); 
    delay(5);
  }

  motorsStop();
}

void doRightTurn_MPU() {
  float target = normalizeAngle(yaw-92.0);
  motorsTurnRightInPlace(170);
  while(abs(normalizeAngle(target-yaw))>yawTolerance){updateMPU(); delay(5);}
  motorsStop(); delay(50);

  unsigned long t0=millis();
  while(!digitalSensor[3] && millis()-t0<1000){readSensors(); mapDigitalSensors(); motorsForwardPWM(120,120); updateMPU(); delay(5);}
  motorsStop();
}

void doUTurn_MPU() {
  float target = normalizeAngle(yaw+180.0);
  motorsTurnLeftInPlace(170);
  while(abs(normalizeAngle(target-yaw))>yawTolerance+1.0){updateMPU(); delay(5);}
  motorsStop(); delay(80);

  unsigned long t0=millis();
  while(!digitalSensor[3] && millis()-t0<1200){readSensors(); mapDigitalSensors(); motorsForwardPWM(120,120); updateMPU(); delay(5);}
  motorsStop();
}

void doLeftTurn_MPU_SLOW() {
  float target = normalizeAngle(yaw+92.0);
  motorsTurnLeftInPlace(150);
  while(abs(normalizeAngle(target-yaw))>yawTolerance){
    updateMPU(); 
    delay(5);
  }
  motorsStop(); delay(50);

  unsigned long t0=millis();

  // while(!digitalSensor[3] && millis()-t0<1000){
  //   readSensors(); 
  //   mapDigitalSensors(); 
  //   motorsForwardPWM(120,120); 
  //   updateMPU(); 
  //   delay(5);
  // }

  // motorsStop();
}

void doRightTurn_MPU_SLOW() {
  float target = normalizeAngle(yaw-80.0);
  motorsTurnRightInPlace(150);
  while(abs(normalizeAngle(target-yaw))>yawTolerance){updateMPU(); delay(5);}
  motorsStop(); delay(50);

  // unsigned long t0=millis();
  // while(!digitalSensor[3] && millis()-t0<1000){readSensors(); mapDigitalSensors(); motorsForwardPWM(120,120); updateMPU(); delay(5);}
  // motorsStop();
}