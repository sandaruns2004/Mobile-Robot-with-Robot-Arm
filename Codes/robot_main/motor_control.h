// ============================================================================
// 🔴 FILE 3: motor_control.h (MOTOR DRIVER & MOVEMENT)
// ============================================================================

#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include "config.h"

int motor_left_speed = 0;
int motor_right_speed = 0;

void motor_init() {
  pinMode(MOTOR_L_PIN1, OUTPUT);
  pinMode(MOTOR_L_PIN2, OUTPUT);
  pinMode(MOTOR_L_PWM, OUTPUT);
  
  pinMode(MOTOR_R_PIN1, OUTPUT);
  pinMode(MOTOR_R_PIN2, OUTPUT);
  pinMode(MOTOR_R_PWM, OUTPUT);
  
  motor_stop();
}

void motor_set_left(int speed) {
  motor_left_speed = constrain(speed, -255, 255);
  
  if (motor_left_speed > 0) {
    digitalWrite(MOTOR_L_PIN1, HIGH);
    digitalWrite(MOTOR_L_PIN2, LOW);
    analogWrite(MOTOR_L_PWM, motor_left_speed);
  } else if (motor_left_speed < 0) {
    digitalWrite(MOTOR_L_PIN1, LOW);
    digitalWrite(MOTOR_L_PIN2, HIGH);
    analogWrite(MOTOR_L_PWM, -motor_left_speed);
  } else {
    digitalWrite(MOTOR_L_PIN1, LOW);
    digitalWrite(MOTOR_L_PIN2, LOW);
    analogWrite(MOTOR_L_PWM, 0);
  }
}

void motor_set_right(int speed) {
  motor_right_speed = constrain(speed, -255, 255);
  
  if (motor_right_speed > 0) {
    digitalWrite(MOTOR_R_PIN1, HIGH);
    digitalWrite(MOTOR_R_PIN2, LOW);
    analogWrite(MOTOR_R_PWM, motor_right_speed);
  } else if (motor_right_speed < 0) {
    digitalWrite(MOTOR_R_PIN1, LOW);
    digitalWrite(MOTOR_R_PIN2, HIGH);
    analogWrite(MOTOR_R_PWM, -motor_right_speed);
  } else {
    digitalWrite(MOTOR_R_PIN1, LOW);
    digitalWrite(MOTOR_R_PIN2, LOW);
    analogWrite(MOTOR_R_PWM, 0);
  }
}

void motor_drive_forward(int speed) {
  motor_set_left(speed);
  motor_set_right(speed);
}

void motor_drive_backward(int speed) {
  motor_drive_forward(-speed);
}

void motor_turn_left(int speed) {
  motor_set_left(speed / 2);
  motor_set_right(speed);
}

void motor_turn_right(int speed) {
  motor_set_left(speed);
  motor_set_right(speed / 2);
}

void motor_spin_left(int speed) {
  motor_set_left(-speed);
  motor_set_right(speed);
}

void motor_spin_right(int speed) {
  motor_set_left(speed);
  motor_set_right(-speed);
}

void motor_stop() {
  motor_set_left(0);
  motor_set_right(0);
}

void motor_test() {
  Serial.println("\n🧪 MOTOR TEST");
  
  Serial.println("  Forward...");
  motor_drive_forward(200);
  delay(1000);
  
  Serial.println("  Left turn...");
  motor_turn_left(200);
  delay(1000);
  
  Serial.println("  Right turn...");
  motor_turn_right(200);
  delay(1000);
  
  Serial.println("  Spin left...");
  motor_spin_left(200);
  delay(1000);
  
  Serial.println("  Spin right...");
  motor_spin_right(200);
  delay(1000);
  
  motor_stop();
  Serial.println("  ✓ Motor test complete\n");
}

#endif