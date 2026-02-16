// ============================================================================
// 🔴 FILE 8: calibration.h (SENSOR CALIBRATION)
// ============================================================================

#ifndef CALIBRATION_H
#define CALIBRATION_H

#include "line_follower.h"
#include "motor_control.h"

void calibrate_line_sensors() {
  Serial.println("\n╔════════════════════════════════════════╗");
  Serial.println("║     LINE SENSOR CALIBRATION           ║");
  Serial.println("╚════════════════════════════════════════╝\n");
  
  // Calibrate white
  Serial.println("📍 Place robot on WHITE surface");
  Serial.println("   Press any key to continue...");
  while (!Serial.available());
  Serial.read();
  
  Serial.println("   Calibrating... ");
  for (int i = 0; i < 150; i++) {
    line_read_raw();
    for (int j = 0; j < NUM_SENSORS; j++) {
      line_calib_white[j] += line_values[j];
    }
    delay(10);
    if (i % 30 == 0) Serial.print(".");
  }
  Serial.println();
  
  for (int j = 0; j < NUM_SENSORS; j++) {
    line_calib_white[j] /= 150;
  }
  
  Serial.println("✓ White calibration complete\n");
  
  // Calibrate black
  Serial.println("📍 Place robot on BLACK surface");
  Serial.println("   Press any key to continue...");
  while (!Serial.available());
  Serial.read();
  
  Serial.println("   Calibrating... ");
  for (int i = 0; i < 150; i++) {
    line_read_raw();
    for (int j = 0; j < NUM_SENSORS; j++) {
      line_calib_black[j] += line_values[j];
    }
    delay(10);
    if (i % 30 == 0) Serial.print(".");
  }
  Serial.println();
  
  for (int j = 0; j < NUM_SENSORS; j++) {
    line_calib_black[j] /= 150;
  }
  
  Serial.println("\n✓ Black calibration complete\n");
  Serial.println("📊 Calibration Values:");
  Serial.println("Sensor | White | Black");
  for (int j = 0; j < NUM_SENSORS; j++) {
    Serial.print("  ");
    Serial.print(j);
    Serial.print("    | ");
    Serial.print(line_calib_white[j]);
    Serial.print("  | ");
    Serial.println(line_calib_black[j]);
  }
  Serial.println();
}

void calibrate_color_sensor() {
  Serial.println("\n╔════════════════════════════════════════╗");
  Serial.println("║     COLOR SENSOR CALIBRATION          ║");
  Serial.println("╚════════════════════════════════════════╝\n");
  
  Serial.println("Reading color values 20 times...\n");
  
  for (int i = 0; i < 20; i++) {
    Serial.print("Reading ");
    Serial.print(i + 1);
    Serial.print(": ");
    color_print();
    delay(200);
  }
  
  Serial.println("\n✓ Color sensor test complete");
  Serial.println("Adjust thresholds in config.h if needed\n");
}

void calibrate_servos() {
  Serial.println("\n╔════════════════════════════════════════╗");
  Serial.println("║     SERVO CALIBRATION MENU            ║");
  Serial.println("╚════════════════════════════════════════╝\n");
  
  Serial.println("Commands:");
  Serial.println("  A - Arm servo");
  Serial.println("  B - Button servo");
  Serial.println("  T - Thrower servo");
  Serial.println("  D - Ball bin servo");
  Serial.println("  E - Exit\n");
  
  bool running = true;
  while (running) {
    if (Serial.available()) {
      char cmd = Serial.read();
      
      if (cmd == 'A' || cmd == 'a') {
        Serial.println("Arm servo: O(pen), C(lose), N(eutral)");
        while (!Serial.available());
        char subcmd = Serial.read();
        if (subcmd == 'O' || subcmd == 'o') arm_open();
        else if (subcmd == 'C' || subcmd == 'c') arm_close();
        else if (subcmd == 'N' || subcmd == 'n') arm_neutral();
      }
      else if (cmd == 'B' || cmd == 'b') {
        Serial.println("Button servo: pushing...");
        button_push();
      }
      else if (cmd == 'T' || cmd == 't') {
        Serial.println("Thrower servo: firing...");
        thrower_fire();
      }
      else if (cmd == 'D' || cmd == 'd') {
        Serial.println("Ball bin servo: O(pen), C(lose)");
        while (!Serial.available());
        char subcmd = Serial.read();
        if (subcmd == 'O' || subcmd == 'o') ball_bin_open();
        else if (subcmd == 'C' || subcmd == 'c') ball_bin_close();
      }
      else if (cmd == 'E' || cmd == 'e') {
        running = false;
      }
    }
  }
  Serial.println("✓ Servo calibration complete\n");
}

void calibrate_motors() {
  Serial.println("\n╔════════════════════════════════════════╗");
  Serial.println("║     MOTOR CALIBRATION                 ║");
  Serial.println("╚════════════════════════════════════════╝\n");
  
  Serial.println("Testing each motor independently...\n");
  
  Serial.println("🔴 LEFT MOTOR - Forward 50%");
  motor_set_left(128);
  delay(2000);
  motor_stop();
  delay(500);
  
  Serial.println("🔴 RIGHT MOTOR - Forward 50%");
  motor_set_right(128);
  delay(2000);
  motor_stop();
  delay(500);
  
  Serial.println("🔴 BOTH MOTORS - Forward 75%");
  motor_drive_forward(192);
  delay(2000);
  motor_stop();
  delay(500);
  
  Serial.println("✓ Motor calibration complete\n");
}

#endif
