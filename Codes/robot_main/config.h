// ============================================================================
// 🔴 FILE 2: config.h (ALL PIN DEFINITIONS & CONSTANTS)
// ============================================================================

#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

// ===== MOTOR PINS (L298N Driver) =====
#define MOTOR_L_PIN1 15    
#define MOTOR_L_PIN2 16    
#define MOTOR_L_PWM 17    

#define MOTOR_R_PIN1 18   
#define MOTOR_R_PIN2 19   
#define MOTOR_R_PWM 20   

// ===== LINE SENSOR PINS (7x TCRT5000 - Analog) =====
#define LINE_SENSOR_1 1
#define LINE_SENSOR_2 2
#define LINE_SENSOR_3 3
#define LINE_SENSOR_4 4  
#define LINE_SENSOR_5 5
#define LINE_SENSOR_6 6
#define LINE_SENSOR_7 7

#define NUM_SENSORS 7

// ===== I2C PINS =====
#define SDA_PIN 8
#define SCL_PIN 9

// ===== SERVO PINS =====
#define SERVO_ARM_PIN 10      
#define SERVO_BUTTON_PIN 11   
#define SERVO_THROW_PIN 12    
#define SERVO_BALL_BIN_PIN 13 

// ===== STATUS LED =====
#define LED_PIN 18

// ===== MOTOR CONSTANTS =====
#define MOTOR_MAX_SPEED 255
#define MOTOR_MIN_SPEED 50
#define ROBOT_BASE_SPEED 180
#define ROBOT_SLOW_SPEED 120
#define ROBOT_FAST_SPEED 220

// ===== LINE FOLLOWING CONSTANTS =====
#define LINE_THRESHOLD 500
#define LINE_LOST_TIMEOUT 500
#define LINE_PID_KP 30.0
#define LINE_PID_KI 5.0
#define LINE_PID_KD 2.0

// ===== TURN CONSTANTS =====
#define TURN_TIME_90 800     // ms for 90° turn
#define TURN_TIME_180 1600   // ms for 180° turn

// ===== COLOR THRESHOLDS =====
#define RED_THRESHOLD_R 150
#define RED_THRESHOLD_G 100
#define RED_THRESHOLD_B 100

#define GREEN_THRESHOLD_R 100
#define GREEN_THRESHOLD_G 150
#define GREEN_THRESHOLD_B 100

#define BLUE_THRESHOLD_R 100
#define BLUE_THRESHOLD_G 100
#define BLUE_THRESHOLD_B 150

// ===== TIMING CONSTANTS =====
#define TASK_TIMEOUT 10000
#define GRIPPER_CLOSE_TIME 400
#define BUTTON_PRESS_TIME 600
#define THROW_DELAY 300

// ===== TASK CONSTANTS =====
#define MAX_BALLS 5
#define MAX_CUBES 2

#endif