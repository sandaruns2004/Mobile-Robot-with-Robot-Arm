// ============================================================================
// 🔴 FILE 9: task_handler.h (ALL TASK LOGIC)
// ============================================================================

#ifndef TASK_HANDLER_H
#define TASK_HANDLER_H

#include "motor_control.h"
#include "line_follower.h"
#include "color_sensor.h"
#include "servo_control.h"
#include "imu_handler.h"

// Global task variables
int task_cubes_collected = 0;
int task_red_cubes = 0;
int task_blue_cubes = 0;

int task_balls_collected = 0;
int task_green_balls = 0;
int task_red_balls = 0;

String tower_color_1 = "NONE";
String tower_color_2 = "NONE";
String tower_after_button = "NONE";

// ===== TASK 1: CUBE COLLECTION & PLACEMENT =====

void task1_initialize() {
  Serial.println("\n╔════════════════════════════════════════╗");
  Serial.println("║  TASK 1: CUBE COLLECTION              ║");
  Serial.println("╚════════════════════════════════════════╝\n");
  
  task_cubes_collected = 0;
  task_red_cubes = 0;
  task_blue_cubes = 0;
}

void task1_approach_and_scan() {
  Serial.println("📍 Scanning for cube...");
  
  // Move forward slowly to find cube
  for (int i = 0; i < 50; i++) {
    motor_drive_forward(ROBOT_SLOW_SPEED);
    delay(50);
    
    color_read();
    String detected = color_identify();
    
    if (detected == "RED" || detected == "BLUE") {
      motor_stop();
      Serial.print("✓ Found cube: ");
      Serial.println(detected);
      
      if (detected == "RED") {
        task_red_cubes++;
      } else {
        task_blue_cubes++;
      }
      
      task_cubes_collected++;
      return;
    }
  }
  
  motor_stop();
  Serial.println("✗ No cube found");
}

void task1_pickup() {
  Serial.println("🤖 Picking up cube...");
  arm_close();
  delay(GRIPPER_CLOSE_TIME);
  Serial.println("✓ Cube picked");
}

void task1_drop_in_socket() {
  Serial.println("🤖 Dropping cube in socket...");
  arm_open();
  delay(GRIPPER_CLOSE_TIME);
  Serial.println("✓ Cube placed");
}

// ===== TASK 2: QUANTUM TOWERS =====

void task2_initialize() {
  Serial.println("\n╔════════════════════════════════════════╗");
  Serial.println("║  TASK 2: QUANTUM TOWERS               ║");
  Serial.println("╚════════════════════════════════════════╝\n");
  
  tower_color_1 = "NONE";
  tower_color_2 = "NONE";
  tower_after_button = "NONE";
}

void task2_read_towers() {
  Serial.println("📍 Reading tower colors...");
  
  motor_stop();
  delay(500);
  
  for (int i = 0; i < 5; i++) {
    color_read();
    String col = color_identify();
    Serial.print("  Reading ");
    Serial.print(i + 1);
    Serial.print(": ");
    Serial.println(col);
    delay(200);
  }
  
  color_read();
  tower_color_1 = color_identify();
  Serial.print("✓ Tower 1: ");
  Serial.println(tower_color_1);
  
  delay(500);
  
  color_read();
  tower_color_2 = color_identify();
  Serial.print("✓ Tower 2: ");
  Serial.println(tower_color_2);
}

void task2_press_button() {
  Serial.println("🤖 Pressing button on unlit tower...");
  button_push();
  Serial.println("✓ Button pressed");
  delay(1000);
}

void task2_read_after_button() {
  Serial.println("📍 Reading tower color after collapse...");
  delay(500);
  
  for (int i = 0; i < 5; i++) {
    color_read();
    String col = color_identify();
    Serial.print("  Reading ");
    Serial.print(i + 1);
    Serial.print(": ");
    Serial.println(col);
    delay(200);
  }
  
  color_read();
  tower_after_button = color_identify();
  Serial.print("✓ New color: ");
  Serial.println(tower_after_button);
}

// ===== TASK 3: FIREWALL MAZE & BALL COLLECTION =====

void task3_initialize() {
  Serial.println("\n╔════════════════════════════════════════╗");
  Serial.println("║  TASK 3: BALL COLLECTION (FIREWALL)   ║");
  Serial.println("╚════════════════════════════════════════╝\n");
  
  task_balls_collected = 0;
  task_green_balls = 0;
  task_red_balls = 0;
}

void task3_wall_follow() {
  Serial.println("🤖 Entering firewall maze with wall following...");
  
  unsigned long maze_start = millis();
  unsigned long maze_timeout = 30000; // 30 second timeout
  
  while (task_balls_collected < MAX_BALLS && millis() - maze_start < maze_timeout) {
    // Wall follow + line follow hybrid
    line_follow_pid(ROBOT_BASE_SPEED);
    
    // Check for ball
    color_read();
    String detected = color_identify();
    
    if (detected == "RED" || detected == "GREEN") {
      motor_stop();
      Serial.print("🎾 Found ball: ");
      Serial.println(detected);
      
      task3_scoop_ball();
      
      if (detected == "GREEN") {
        task_green_balls++;
      } else {
        task_red_balls++;
      }
      
      task_balls_collected++;
      delay(500);
    }
    
    delay(10);
  }
  
  motor_stop();
  Serial.print("✓ Collected ");
  Serial.print(task_balls_collected);
  Serial.print(" balls (");
  Serial.print(task_green_balls);
  Serial.println(" green)");
}

void task3_scoop_ball() {
  Serial.println("  🤖 Scooping ball...");
  arm_close();
  delay(GRIPPER_CLOSE_TIME);
  arm_open();
  delay(GRIPPER_CLOSE_TIME);
  ball_bin_open();
  delay(300);
  ball_bin_close();
  Serial.println("  ✓ Ball stored");
}

// ===== TASK 4: BALL THROWING =====

void task4_initialize() {
  Serial.println("\n╔════════════════════════════════════════╗");
  Serial.println("║  TASK 4: BALL THROWING                ║");
  Serial.println("╚════════════════════════════════════════╝\n");
}

void task4_navigate_to_throw_zone() {
  Serial.println("🤖 Navigating to throwing zone...");
  
  // Use line following to reach throwing circle
  for (int i = 0; i < 500; i++) {
    line_follow_pid(ROBOT_BASE_SPEED);
    delay(10);
  }
  
  motor_stop();
  Serial.println("✓ Reached throwing zone");
}

void task4_throw_all_balls() {
  Serial.println("🤖 Throwing all collected balls...");
  
  for (int i = 0; i < task_balls_collected; i++) {
    ball_bin_open();
    delay(200);
    thrower_fire();
    delay(THROW_DELAY);
    ball_bin_close();
    
    Serial.print("  ✓ Ball ");
    Serial.print(i + 1);
    Serial.println(" thrown");
    
    delay(500);
  }
  
  Serial.println("✓ All balls thrown");
}

// ===== TASK 5: ENERGY CELL =====

void task5_initialize() {
  Serial.println("\n╔════════════════════════════════════════╗");
  Serial.println("║  TASK 5: ENERGY CELL                  ║");
  Serial.println("╚════════════════════════════════════════╝\n");
}

void task5_identify_cell() {
  Serial.println("📍 Identifying energy cell...");
  
  for (int i = 0; i < 10; i++) {
    color_read();
    String cell = color_identify();
    Serial.print("  Reading ");
    Serial.print(i + 1);
    Serial.print(": ");
    Serial.println(cell);
    delay(200);
  }
}

void task5_signal_judge() {
  Serial.println("📢 Signaling judge...");
  led_blink(5, 300);
  Serial.println("✓ Signal sent");
}

void task5_insert_cell() {
  Serial.println("🤖 Inserting energy cell...");
  arm_close();
  delay(GRIPPER_CLOSE_TIME);
  delay(1000);
  arm_open();
  Serial.println("✓ Cell inserted");
}

#endif
