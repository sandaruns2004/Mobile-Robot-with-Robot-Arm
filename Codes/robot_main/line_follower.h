// ============================================================================
// 🔴 FILE 4: line_follower.h (7-SENSOR LINE FOLLOWING WITH PID)
// ============================================================================

#ifndef LINE_FOLLOWER_H
#define LINE_FOLLOWER_H

#include "config.h"
#include "motor_control.h"

int line_values[NUM_SENSORS] = {0};
int line_calib_black[NUM_SENSORS] = {0};
int line_calib_white[NUM_SENSORS] = {0};
unsigned long line_lost_time = 0;

float pid_error_prev = 0;
float pid_integral = 0;

void line_sensor_init() {
  pinMode(LINE_SENSOR_1, INPUT);
  pinMode(LINE_SENSOR_2, INPUT);
  pinMode(LINE_SENSOR_3, INPUT);
  pinMode(LINE_SENSOR_4, INPUT);
  pinMode(LINE_SENSOR_5, INPUT);
  pinMode(LINE_SENSOR_6, INPUT);
  pinMode(LINE_SENSOR_7, INPUT);
}

void line_read_raw() {
  line_values[0] = analogRead(LINE_SENSOR_1);
  line_values[1] = analogRead(LINE_SENSOR_2);
  line_values[2] = analogRead(LINE_SENSOR_3);
  line_values[3] = analogRead(LINE_SENSOR_4);
  line_values[4] = analogRead(LINE_SENSOR_5);
  line_values[5] = analogRead(LINE_SENSOR_6);
  line_values[6] = analogRead(LINE_SENSOR_7);
}

void line_print_values() {
  Serial.print("Sensors: ");
  for (int i = 0; i < NUM_SENSORS; i++) {
    Serial.print(line_values[i]);
    Serial.print(" ");
  }
  Serial.println();
}

float line_calculate_position() {
  line_read_raw();
  
  float weighted_sum = 0;
  float sensor_sum = 0;
  
  for (int i = 0; i < NUM_SENSORS; i++) {
    int norm_val = map(line_values[i], line_calib_white[i], line_calib_black[i], 0, 1000);
    norm_val = constrain(norm_val, 0, 1000);
    
    weighted_sum += (i - 3) * norm_val;
    sensor_sum += norm_val;
  }
  
  if (sensor_sum == 0) return 0;
  return weighted_sum / sensor_sum / 1000.0 * 6.0;
}

void line_follow_pid(int base_speed) {
  float pos = line_calculate_position();
  
  float error = pos;
  pid_integral += error;
  pid_integral = constrain(pid_integral, -100, 100);
  
  float derivative = error - pid_error_prev;
  pid_error_prev = error;
  
  float correction = (LINE_PID_KP * error) + (LINE_PID_KI * pid_integral) + (LINE_PID_KD * derivative);
  correction = constrain(correction, -100, 100);
  
  int left_speed = base_speed - correction;
  int right_speed = base_speed + correction;
  
  left_speed = constrain(left_speed, MOTOR_MIN_SPEED, MOTOR_MAX_SPEED);
  right_speed = constrain(right_speed, MOTOR_MIN_SPEED, MOTOR_MAX_SPEED);
  
  motor_set_left(left_speed);
  motor_set_right(right_speed);
}

bool line_is_lost() {
  float pos = line_calculate_position();
  if (abs(pos) > 2.5) {
    if (line_lost_time == 0) {
      line_lost_time = millis();
    }
    if (millis() - line_lost_time > LINE_LOST_TIMEOUT) {
      return true;
    }
  } else {
    line_lost_time = 0;
  }
  return false;
}

bool line_at_intersection() {
  line_read_raw();
  int count = 0;
  for (int i = 0; i < NUM_SENSORS; i++) {
    if (line_values[i] > LINE_THRESHOLD) count++;
  }
  return count >= 5;
}

#endif
