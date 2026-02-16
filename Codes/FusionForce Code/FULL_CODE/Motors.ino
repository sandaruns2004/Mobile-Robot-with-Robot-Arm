// -------------------- Motor Functions --------------------
void motorsForwardPWM(int pwmLeft,int pwmRight) {
  digitalWrite(motorAIN1, LOW); 
  digitalWrite(motorAIN2,HIGH);
  digitalWrite(motorBIN1, LOW); 
  digitalWrite(motorBIN2,HIGH);

  pwmLeft=constrain(pwmLeft,0,PWM_MAX);
  pwmRight=constrain(pwmRight,0,PWM_MAX);

  if(pwmLeft>0 && pwmLeft<MIN_MOTOR_WHEN_MOVING){
    pwmLeft=MIN_MOTOR_WHEN_MOVING;
  }
  if(pwmRight>0 && pwmRight<MIN_MOTOR_WHEN_MOVING){
    pwmRight=MIN_MOTOR_WHEN_MOVING;
  }
  
  ledcWrite(motorPWMA,pwmRight);
  ledcWrite(motorPWMB,pwmLeft);
}

void motorsBackwardPWM(int pwmLeft,int pwmRight) {
  digitalWrite(motorAIN1, HIGH); 
  digitalWrite(motorAIN2,LOW);
  digitalWrite(motorBIN1, HIGH); 
  digitalWrite(motorBIN2,LOW);

  pwmLeft=constrain(pwmLeft,0,PWM_MAX);
  pwmRight=constrain(pwmRight,0,PWM_MAX);

  if(pwmLeft>0 && pwmLeft<MIN_MOTOR_WHEN_MOVING){
    pwmLeft=MIN_MOTOR_WHEN_MOVING;
  }
  if(pwmRight>0 && pwmRight<MIN_MOTOR_WHEN_MOVING){
    pwmRight=MIN_MOTOR_WHEN_MOVING;
  }
  
  ledcWrite(motorPWMA,pwmRight);
  ledcWrite(motorPWMB,pwmLeft);
}

void motorsStop() {
  digitalWrite(motorAIN1,LOW); 
  digitalWrite(motorAIN2,LOW);
  digitalWrite(motorBIN1,LOW); 
  digitalWrite(motorBIN2,LOW);
  ledcWrite(pwmChannelA,0); 
  ledcWrite(pwmChannelB,0);
}

void motorsTurnLeftInPlace(int pwm) {
  digitalWrite(motorAIN1,LOW); 
  digitalWrite(motorAIN2,HIGH);
  digitalWrite(motorBIN1,HIGH); 
  digitalWrite(motorBIN2,LOW);
  ledcWrite(motorPWMA,pwm); 
  ledcWrite(motorPWMB,pwm);
}

void motorsTurnRightInPlace(int pwm) {
  digitalWrite(motorAIN1,HIGH); 
  digitalWrite(motorAIN2,LOW);
  digitalWrite(motorBIN1,LOW); 
  digitalWrite(motorBIN2,HIGH);
  ledcWrite(motorPWMA,pwm); 
  ledcWrite(motorPWMB,pwm);
}

void motorstest() {
  digitalWrite(motorAIN1, LOW);
  digitalWrite(motorAIN2, HIGH);
  digitalWrite(motorBIN1, LOW);
  digitalWrite(motorBIN2, HIGH);
  ledcWrite(motorPWMA, speedB);
  ledcWrite(motorPWMB, speedA);
}