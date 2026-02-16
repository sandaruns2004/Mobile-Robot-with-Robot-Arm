// ============================================================================
// 🔴 FILE 11: menu_system.h (SERIAL MENU & COMMANDS)
// ============================================================================

#ifndef MENU_SYSTEM_H
#define MENU_SYSTEM_H

#include "calibration.h"
#include "state_machine.h"

void print_menu() {
  Serial.println("\n╔════════════════════════════════════════╗");
  Serial.println("║       ROBOT CONTROL MENU              ║");
  Serial.println("╠════════════════════════════════════════╣");
  Serial.println("║ C - Calibrate Line Sensors            ║");
  Serial.println("║ L - Line Follow Test                  ║");
  Serial.println("║ M - Motor Test                        ║");
  Serial.println("║ S - Servo Test                        ║");
  Serial.println("║ T - Color Test                        ║");
  Serial.println("║ I - IMU Test                          ║");
  Serial.println("║ V - Servo Calibration                 ║");
  Serial.println("║ W - Motor Calibration                 ║");
  Serial.println("║ F - Full Calibration                  ║");
  Serial.println("║ G - GO! Start Mission                 ║");
  Serial.println("║ H - Help                              ║");
  Serial.println("╚════════════════════════════════════════╝\n");
}

void handle_menu_input(char cmd) {
  switch (cmd) {
    case 'C':
    case 'c':
      calibrate_line_sensors();
      break;
    
    case 'L':
    case 'l':
      Serial.println("\n🧪 LINE FOLLOW TEST - 10 seconds");
      state_timer = millis();
      while (millis() - state_timer < 10000) {
        line_follow_pid(ROBOT_BASE_SPEED);
        delay(10);
      }
      motor_stop();
      Serial.println("✓ Test complete\n");
      print_menu();
      break;
    
    case 'M':
    case 'm':
      motor_test();
      print_menu();
      break;
    
    case 'S':
    case 's':
      servo_test();
      print_menu();
      break;
    
    case 'T':
    case 't':
      calibrate_color_sensor();
      print_menu();
      break;
    
    case 'I':
    case 'i':
      Serial.println("\n🧪 IMU TEST - 10 readings");
      for (int i = 0; i < 10; i++) {
        imu_update();
        imu_print();
        delay(500);
      }
      Serial.println("✓ Test complete\n");
      print_menu();
      break;
    
    case 'V':
    case 'v':
      calibrate_servos();
      print_menu();
      break;
    
    case 'W':
    case 'w':
      calibrate_motors();
      print_menu();
      break;
    
    case 'F':
    case 'f':
      Serial.println("\n🔧 RUNNING FULL CALIBRATION...\n");
      calibrate_line_sensors();
      delay(1000);
      calibrate_motors();
      delay(1000);
      calibrate_servos();
      delay(1000);
      Serial.println("✓ Full calibration complete\n");
      print_menu();
      break;
    
    case 'G':
    case 'g':
      Serial.println("\n🚀 STARTING MISSION...\n");
      led_on();
      state_change(STATE_LINE_FOLLOW_1);
      break;
    
    case 'H':
    case 'h':
      print_menu();
      break;
    
    default:
      Serial.println("? Unknown command. Press H for help.");
      break;
  }
}

#endif

