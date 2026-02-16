// ============================================================================
// 🔴 FILE 10: state_machine.h (MAIN STATE FLOW)
// ============================================================================

#ifndef STATE_MACHINE_H
#define STATE_MACHINE_H

#include "task_handler.h"

enum RobotState {
  STATE_MENU,
  STATE_LINE_FOLLOW_1,
  STATE_TASK_1,
  STATE_LINE_FOLLOW_2,
  STATE_TASK_2,
  STATE_LINE_FOLLOW_3,
  STATE_TASK_3,
  STATE_TASK_4,
  STATE_TASK_5,
  STATE_COMPLETE,
  STATE_ERROR
};

RobotState current_state = STATE_MENU;
unsigned long state_timer = 0;
unsigned long task_duration = 0;

void state_init() {
  current_state = STATE_MENU;
}

void state_change(RobotState new_state) {
  current_state = new_state;
  state_timer = millis();
  Serial.print("\n📌 State: ");
  Serial.println(new_state);
}

void handle_state() {
  switch (current_state) {
    
    case STATE_MENU:
      motor_stop();
      break;
    
    case STATE_LINE_FOLLOW_1:
      line_follow_pid(ROBOT_BASE_SPEED);
      if (millis() - state_timer > 10000) {
        task1_initialize();
        state_change(STATE_TASK_1);
      }
      break;
    
    case STATE_TASK_1:
      task_duration = millis() - state_timer;
      if (task_duration < 3000) {
        task1_approach_and_scan();
        task1_pickup();
        task1_drop_in_socket();
      } else {
        state_change(STATE_LINE_FOLLOW_2);
      }
      break;
    
    case STATE_LINE_FOLLOW_2:
      line_follow_pid(ROBOT_BASE_SPEED);
      if (millis() - state_timer > 10000) {
        task2_initialize();
        state_change(STATE_TASK_2);
      }
      break;
    
    case STATE_TASK_2:
      task_duration = millis() - state_timer;
      if (task_duration < 2000) {
        task2_read_towers();
      } else if (task_duration < 3000) {
        task2_press_button();
      } else if (task_duration < 5000) {
        task2_read_after_button();
      } else {
        state_change(STATE_LINE_FOLLOW_3);
      }
      break;
    
    case STATE_LINE_FOLLOW_3:
      line_follow_pid(ROBOT_BASE_SPEED);
      if (millis() - state_timer > 10000) {
        task3_initialize();
        state_change(STATE_TASK_3);
      }
      break;
    
    case STATE_TASK_3:
      task3_wall_follow();
      state_change(STATE_TASK_4);
      break;
    
    case STATE_TASK_4:
      task_duration = millis() - state_timer;
      if (task_duration < 2000) {
        task4_initialize();
        task4_navigate_to_throw_zone();
      } else {
        task4_throw_all_balls();
        state_change(STATE_TASK_5);
      }
      break;
    
    case STATE_TASK_5:
      task_duration = millis() - state_timer;
      if (task_duration < 1000) {
        task5_initialize();
      } else if (task_duration < 3000) {
        task5_identify_cell();
      } else if (task_duration < 4000) {
        task5_signal_judge();
      } else if (task_duration < 6000) {
        task5_insert_cell();
      } else {
        state_change(STATE_COMPLETE);
      }
      break;
    
    case STATE_COMPLETE:
      motor_stop();
      if (millis() - state_timer < 500) {
        Serial.println("\n╔════════════════════════════════════════╗");
        Serial.println("║  ✅ MISSION COMPLETE!                ║");
        Serial.println("╚════════════════════════════════════════╝\n");
        Serial.println("Summary:");
        Serial.print("  Cubes: ");
        Serial.print(task_red_cubes);
        Serial.print(" RED, ");
        Serial.print(task_blue_cubes);
        Serial.println(" BLUE");
        Serial.print("  Balls: ");
        Serial.print(task_balls_collected);
        Serial.print(" total, ");
        Serial.print(task_green_balls);
        Serial.println(" GREEN");
        Serial.print("  Towers: ");
        Serial.print(tower_color_1);
        Serial.print(", ");
        Serial.print(tower_color_2);
        Serial.print(" → ");
        Serial.println(tower_after_button);
      }
      delay(100);
      break;
    
    case STATE_ERROR:
      motor_stop();
      led_blink(10, 100);
      break;
  }
}

#endif
