// ============================================================================
// 🔴 FILE 1: robot_main.ino (MAIN SKETCH)
// ============================================================================

#include "config.h"
#include "motor_control.h"
#include "line_follower.h"
#include "color_sensor.h"
#include "imu_handler.h"
#include "servo_control.h"
#include "task_handler.h"
#include "state_machine.h"
#include "calibration.h"
#include "menu_system.h"

void setup() {
  Serial.begin(115200);
  delay(2000);
  
  Serial.println("\n\n╔════════════════════════════════════════╗");
  Serial.println("║  ROBOT MAIN CONTROLLER - ESP32-S3     ║");
  Serial.println("║  v1.0 - Competition Ready             ║");
  Serial.println("╚════════════════════════════════════════╝\n");
  
  // Initialize all subsystems
  Serial.println("🔧 Initializing subsystems...");
  motor_init();
  Serial.println("  ✓ Motor driver ready");
  
  line_sensor_init();
  Serial.println("  ✓ Line sensors ready");
  
  color_sensor_init();
  Serial.println("  ✓ Color sensor ready");
  
  imu_init();
  Serial.println("  ✓ IMU ready");
  
  servo_init();
  Serial.println("  ✓ Servos ready");
  
  led_init();
  Serial.println("  ✓ LED ready");
  
  state_init();
  Serial.println("  ✓ State machine ready");
  
  Serial.println("\n✅ All systems initialized!");
  Serial.println("\n📋 Enter command: (C)alibrate, (M)enu, (S)tart\n");
}

void loop() {
  // Update IMU
  imu_update();
  
  // Check for serial input
  if (Serial.available()) {
    char cmd = Serial.read();
    handle_menu_input(cmd);
  }
  
  // Main state machine
  handle_state();
  
  delay(10); // 10ms loop cycle
}

void led_init() {
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
}

void led_on() {
  digitalWrite(LED_PIN, HIGH);
}

void led_off() {
  digitalWrite(LED_PIN, LOW);
}

void led_blink(int times, int ms) {
  for (int i = 0; i < times; i++) {
    digitalWrite(LED_PIN, HIGH);
    delay(ms);
    digitalWrite(LED_PIN, LOW);
    delay(ms);
  }
}