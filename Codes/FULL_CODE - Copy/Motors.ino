// -------------------- Motor helpers --------------------
void motorsForwardPWM(int pwmLeft, int pwmRight) {
  // left = motor A, right = motor B, both forward
  digitalWrite(motorAIN1, LOW);
  digitalWrite(motorAIN2, HIGH);
  digitalWrite(motorBIN1, LOW);
  digitalWrite(motorBIN2, HIGH);

  pwmLeft = constrain(pwmLeft, 0, PWM_MAX);
  pwmRight = constrain(pwmRight, 0, PWM_MAX);

  if (pwmLeft > 0 && pwmLeft < MIN_MOTOR_WHEN_MOVING) pwmLeft = MIN_MOTOR_WHEN_MOVING;
  if (pwmRight > 0 && pwmRight < MIN_MOTOR_WHEN_MOVING) pwmRight = MIN_MOTOR_WHEN_MOVING;

  // note: ledcWrite(channel, value)
  ledcWrite(pwmChannelA, pwmRight); // mapping consistent with previous code
  ledcWrite(pwmChannelB, pwmLeft);
}

void motorsBackwardPWM(int pwmLeft, int pwmRight) {
  digitalWrite(motorAIN1, HIGH);
  digitalWrite(motorAIN2, LOW);
  digitalWrite(motorBIN1, HIGH);
  digitalWrite(motorBIN2, LOW);

  pwmLeft = constrain(pwmLeft, 0, PWM_MAX);
  pwmRight = constrain(pwmRight, 0, PWM_MAX);
  if (pwmLeft > 0 && pwmLeft < MIN_MOTOR_WHEN_MOVING) pwmLeft = MIN_MOTOR_WHEN_MOVING;
  if (pwmRight > 0 && pwmRight < MIN_MOTOR_WHEN_MOVING) pwmRight = MIN_MOTOR_WHEN_MOVING;

  ledcWrite(pwmChannelA, pwmRight);
  ledcWrite(pwmChannelB, pwmLeft);
}

void motorsStop() {
  digitalWrite(motorAIN1, LOW);
  digitalWrite(motorAIN2, LOW);
  digitalWrite(motorBIN1, LOW);
  digitalWrite(motorBIN2, LOW);
  ledcWrite(pwmChannelA, 0);
  ledcWrite(pwmChannelB, 0);
}

// in-place left turn: left backward, right forward
void motorsTurnLeftInPlace(int pwm) {
  digitalWrite(motorAIN1, LOW);
  digitalWrite(motorAIN2, HIGH); // A backward
  digitalWrite(motorBIN1, HIGH);
  digitalWrite(motorBIN2, LOW);  // B forward
  ledcWrite(pwmChannelA, pwm);
  ledcWrite(pwmChannelB, pwm);
}

// in-place right turn: left forward, right backward
void motorsTurnRightInPlace(int pwm) {
  digitalWrite(motorAIN1, HIGH);
  digitalWrite(motorAIN2, LOW); // A forward
  digitalWrite(motorBIN1, LOW);
  digitalWrite(motorBIN2, HIGH); // B backward
  ledcWrite(pwmChannelA, pwm);
  ledcWrite(pwmChannelB, pwm);
}

// small wrappers to keep names readable
void motorsTurnLeft(int pwmLeft, int pwmRight) {
  motorsTurnLeftInPlace(max(pwmLeft, pwmRight));
}
void motorsTurnRight(int pwmLeft, int pwmRight) {
  motorsTurnRightInPlace(max(pwmLeft, pwmRight));
}