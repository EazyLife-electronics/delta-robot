#pragma once
// =====================================================================
//  EAZY LIFE Delta Robot - OPEN-LOOP v2  (all tunable numbers live here)
// =====================================================================
#include <Arduino.h>

// -------------------- Pins --------------------
const byte SERVO_A_PIN = 3;
const byte SERVO_B_PIN = 5;
const byte SERVO_C_PIN = 6;
const byte GRIPPER_PIN = 9;
const byte WRIST_PIN   = 10;
const byte FN_LED_PIN  = 13;

// -------------------- Optional LCD --------------------
// Set to 0 when the LCD/backpack is not installed; set to 1 to enable it.
#define ENABLE_LCD 0
const byte          LCD_ADDR            = 0x27;
const unsigned long LCD_I2C_CLOCK       = 100000UL;
const unsigned long LCD_ROW_INTERVAL_MS = 60;       // at most ONE row is rewritten per interval
const unsigned long LCD_MESSAGE_MS      = 1200;     // how long pop-up messages stay on screen
const bool          LCD_UPDATE_DURING_TRAVEL = false; // false = no I2C traffic while the arm is moving

// -------------------- Geometry (measure and calibrate!) --------------------
const float BASE_RADIUS     = 60.0f;
const float PLATFORM_RADIUS = 45.0f;
const float BASE_F     = BASE_RADIUS * 1.73205080757f;
const float PLATFORM_E = PLATFORM_RADIUS * 1.73205080757f;
const float UPPER_RF   = 150.0f;
const float LOWER_RE   = 260.0f;
const float X_MIN = -200, X_MAX = 200;
const float Y_MIN = -200, Y_MAX = 200;
const float Z_MIN = -240, Z_MAX = -20;

// -------------------- Delta servo mapping (index 0=A, 1=B, 2=C) --------------------
// IK angle -> (reverse) -> + offset -> "servo angle" in degrees (90 = upper arm horizontal)
const float SERVO_OFFSET_DEG[3] = { 90, 90, 90 };
const bool  SERVO_REVERSE[3]    = { true, true, true };
const int   SERVO_MIN_ANGLE = 10, SERVO_MAX_ANGLE = 170;

// Servo angle -> pulse width, PER SERVO.   us = US90 + (angle - 90) * US_PER_DEG
// Defaults reproduce the old Servo.write() mapping (544..2400 us over 0..180 deg).
// Run the calibrate_servos sketch and replace these with measured values.
const float SERVO_US90[3]       = { 1472.0f, 1472.0f, 1472.0f };
const float SERVO_US_PER_DEG[3] = { 10.311f, 10.311f, 10.311f };
const int   SERVO_US_MIN = 500, SERVO_US_MAX = 2500;   // hard clamp, protect the servos

// -------------------- Gripper / wrist (plain angle servos) --------------------
const int GRIPPER_MIN_ANGLE = 40,  GRIPPER_MAX_ANGLE = 140, GRIPPER_START_ANGLE = 90;
const int WRIST_MIN_ANGLE   = 0,   WRIST_MAX_ANGLE   = 180, WRIST_START_ANGLE   = 90;

// -------------------- Playback motion profile --------------------
const unsigned long MOTION_TICK_MS = 20;      // one servo frame; commands are sent once per tick
const float PLAY_SPEED_MIN_MMS = 8.0f;        // cruise speed at step level 0
const float PLAY_SPEED_MAX_MMS = 80.0f;       // cruise speed at step level 14
const float PLAY_ACCEL_MMS2    = 150.0f;      // maximum Cartesian acceleration (mm/s^2)
const float PLAY_JERK_MMS3     = 1200.0f;     // maximum Cartesian jerk (mm/s^3); provisional starting limit

// -------------------- Home / park (open loop cannot read the real arm position) --------------------
const float HOME_X = 0, HOME_Y = 0, HOME_Z = -150;
const float PARK_X = 0, PARK_Y = 0, PARK_Z = -150;
const float GOTO_SPEED_MMS  = 25.0f;          // provisional; validate unloaded at low speed first
const float GOTO_ACCEL_MMS2 = 80.0f;
const float GOTO_JERK_MMS3  = 400.0f;
const unsigned long CHORD_HOLD_MS = 1000;
const unsigned long PLAYBACK_RAMP_MS = 1000;  // smooth pause/resume/stop clock ramp

// -------------------- Manual jog (velocity mode) --------------------
const float JOG_SPEED_MIN_MMS = 3.0f;         // jog speed at step level 0
const float JOG_SPEED_MAX_MMS = 40.0f;        // jog speed at step level 14
const float JOG_ACCEL_MMS2    = 120.0f;       // jog acceleration limit (mm/s^2)
const float JOG_JERK_MMS3     = 800.0f;       // jog jerk limit (mm/s^3)

// -------------------- Debug --------------------
// 1 = start Serial at 115200 and print the joint-demand report after each playback move.
// Keep 0 for normal runs: UART interrupts can disturb the servo pulses.
#define DEBUG_DEMAND 0

// -------------------- UI timing / limits --------------------
const unsigned long DEBOUNCE_MS             = 35;
const unsigned long MANUAL_REPEAT_MS        = 120;
const unsigned long STEP_ADJUST_REPEAT_MS   = 300;
const unsigned long RECORD_IDLE_FINALIZE_MS = 5000;
const unsigned long WAYPOINT_SETTLE_MS      = 150;   // was 250: ramps remove most of the shake
const unsigned long GRIPPER_SETTLE_MS       = 400;
const unsigned long WRIST_SETTLE_MS         = 400;

const byte MAX_EVENTS     = 20;
const byte STEP_LEVEL_MIN = 0;
const byte STEP_LEVEL_MAX = 14;
