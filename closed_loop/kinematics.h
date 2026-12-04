#pragma once
// Inverse kinematics + servo output (microsecond resolution, per-servo calibration)
#include <Arduino.h>
#include <Servo.h>
#include <math.h>
#include "config.h"
#include "servo_demand.h"
#include "feedback.h"

Servo servoA, servoB, servoC, servoGripper, servoWrist;

// Current commanded tip position (mm)
float targetX = 0, targetY = 0, targetZ = -150;
bool deltaServosAttached = false;
bool gripperAttached = false;
bool wristAttached = false;

const float TAN30  = 0.57735026919f;
const float SIN120 = 0.86602540378f;
const float COS120 = -0.5f;
const float PI_F   = 3.14159265359f;
float radToDeg(float r) { return r * 180.0f / PI_F; }

// One arm in its own YZ plane. Returns the upper-arm angle in radians.
bool deltaAngleYZ(float x0, float y0, float z0, float &theta) {
  if (fabs(z0) < 0.001f) return false;
  float y1 = -0.5f * TAN30 * BASE_F;
  y0 -= 0.5f * TAN30 * PLATFORM_E;
  float a = (x0*x0 + y0*y0 + z0*z0 + UPPER_RF*UPPER_RF - LOWER_RE*LOWER_RE - y1*y1) / (2.0f * z0);
  float b = (y1 - y0) / z0;
  float d = -(a + b*y1)*(a + b*y1) + UPPER_RF*(b*b*UPPER_RF + UPPER_RF);
  if (d < 0) return false;
  float yj = (y1 - a*b - sqrt(d)) / (b*b + 1.0f);
  float zj = a + b*yj;
  theta = atan2(-zj, y1 - yj);
  return isfinite(theta);
}

// Outputs FLOAT servo angles in degrees (no rounding any more).
bool deltaIK(float x, float y, float z, float &a, float &b, float &c) {
  float t[3];
  if (!deltaAngleYZ(x, y, z, t[0])) return false;
  if (!deltaAngleYZ(x*COS120 + y*SIN120, y*COS120 - x*SIN120, z, t[1])) return false;
  if (!deltaAngleYZ(x*COS120 - y*SIN120, y*COS120 + x*SIN120, z, t[2])) return false;
  float ang[3];
  for (byte i = 0; i < 3; i++) {
    ang[i] = radToDeg(t[i]);
    if (SERVO_REVERSE[i]) ang[i] = -ang[i];
    ang[i] += SERVO_OFFSET_DEG[i];
    if (ang[i] < SERVO_MIN_ANGLE || ang[i] > SERVO_MAX_ANGLE) return false;
  }
  a = ang[0]; b = ang[1]; c = ang[2];
  return true;
}

bool insideWorkspace(float x, float y, float z) {
  return x >= X_MIN && x <= X_MAX &&
         y >= Y_MIN && y <= Y_MAX &&
         z >= Z_MIN && z <= Z_MAX;
}

bool validXYZ(float x, float y, float z) {
  float a, b, c;
  return insideWorkspace(x, y, z) && deltaIK(x, y, z, a, b, c);
}

int angleToUs(byte i, float angleDeg) {
  float us = SERVO_US90[i] + (angleDeg - 90.0f) * SERVO_US_PER_DEG[i];
  return constrain((int)lroundf(us), SERVO_US_MIN, SERVO_US_MAX);
}

bool moveToXYZ(float x, float y, float z) {
  float a, b, c;
  if (!insideWorkspace(x, y, z) || !deltaIK(x, y, z, a, b, c)) return false;
  servoDemandUpdate(a,b,c,millis());
  // Attach only when the first valid motion is actually commanded.
  if (!deltaServosAttached) {
    servoA.attach(SERVO_A_PIN, SERVO_US_MIN, SERVO_US_MAX);
    servoB.attach(SERVO_B_PIN, SERVO_US_MIN, SERVO_US_MAX);
    servoC.attach(SERVO_C_PIN, SERVO_US_MIN, SERVO_US_MAX);
    deltaServosAttached = true;
  }
  // The MG996R internal controller handles positioning. Feedback only
  // observes how closely each axis follows these commanded angles.
  feedbackSetTarget(0, a);
  feedbackSetTarget(1, b);
  feedbackSetTarget(2, c);

  servoA.writeMicroseconds(angleToUs(0, a));
  servoB.writeMicroseconds(angleToUs(1, b));
  servoC.writeMicroseconds(angleToUs(2, c));
  targetX = x; targetY = y; targetZ = z;
  return true;
}

// -------------------- Gripper / wrist --------------------
int gripperAngle = GRIPPER_START_ANGLE;
int wristAngle   = WRIST_START_ANGLE;

void setGripper(int angle) {
  gripperAngle = constrain(angle, GRIPPER_MIN_ANGLE, GRIPPER_MAX_ANGLE);
  if (!gripperAttached) { servoGripper.attach(GRIPPER_PIN); gripperAttached = true; }
  servoGripper.write(gripperAngle);
}

void setWrist(int angle) {
  wristAngle = constrain(angle, WRIST_MIN_ANGLE, WRIST_MAX_ANGLE);
  if (!wristAttached) { servoWrist.attach(WRIST_PIN); wristAttached = true; }
  servoWrist.write(wristAngle);
}
