/*
  EazyLife Delta Robot - Nano inverse-kinematics timing benchmark

  Measures deltaIK() only. It does not attach servos or generate servo pulses.
  Upload to an Arduino Nano with the robot servo supply disconnected.
  The result is a software execution-time measurement, not a full moveToXYZ()
  timing measurement (which also includes servo writes and optional feedback).
*/

#include <Arduino.h>
#include "../../openloop/kinematics.h"

const float IK_BENCH_STEP_MM = 20.0f;

uint32_t validCount = 0;
uint32_t invalidCount = 0;
uint32_t totalValidUs = 0;
uint32_t maxValidUs = 0;
uint32_t maxAttemptUs = 0;
float maxValidX = 0, maxValidY = 0, maxValidZ = 0;
float maxAttemptX = 0, maxAttemptY = 0, maxAttemptZ = 0;

void benchmarkPoint(float x, float y, float z) {
  float a, b, c;
  uint32_t startUs = micros();
  bool valid = deltaIK(x, y, z, a, b, c);
  uint32_t elapsedUs = micros() - startUs;

  if (elapsedUs > maxAttemptUs) {
    maxAttemptUs = elapsedUs;
    maxAttemptX = x; maxAttemptY = y; maxAttemptZ = z;
  }

  if (valid) {
    validCount++;
    totalValidUs += elapsedUs;
    if (elapsedUs > maxValidUs) {
      maxValidUs = elapsedUs;
      maxValidX = x; maxValidY = y; maxValidZ = z;
    }
  } else {
    invalidCount++;
  }
}

void setup() {
  Serial.begin(115200);
  Serial.println(F("\nEazyLife Delta IK benchmark"));
  Serial.println(F("No servo attach or movement is performed."));
  Serial.println(F("Grid step: 20 mm across configured XYZ bounds."));
  Serial.print(F("X bounds: ")); Serial.print(X_MIN); Serial.print(F(" .. ")); Serial.println(X_MAX);
  Serial.print(F("Y bounds: ")); Serial.print(Y_MIN); Serial.print(F(" .. ")); Serial.println(Y_MAX);
  Serial.print(F("Z bounds: ")); Serial.print(Z_MIN); Serial.print(F(" .. ")); Serial.println(Z_MAX);

  for (float z = Z_MIN; z <= Z_MAX; z += IK_BENCH_STEP_MM) {
    for (float x = X_MIN; x <= X_MAX; x += IK_BENCH_STEP_MM) {
      for (float y = Y_MIN; y <= Y_MAX; y += IK_BENCH_STEP_MM) {
        benchmarkPoint(x, y, z);
      }
    }
  }

  Serial.print(F("Valid points: ")); Serial.println(validCount);
  Serial.print(F("Invalid points: ")); Serial.println(invalidCount);
  Serial.print(F("Average valid deltaIK: "));
  Serial.print(validCount ? (float)totalValidUs / (float)validCount : 0.0f, 2);
  Serial.println(F(" us"));
  Serial.print(F("Maximum valid deltaIK: ")); Serial.print(maxValidUs); Serial.println(F(" us"));
  Serial.print(F("At XYZ: "));
  Serial.print(maxValidX, 1); Serial.print(',');
  Serial.print(maxValidY, 1); Serial.print(',');
  Serial.println(maxValidZ, 1);
  Serial.print(F("Maximum attempted deltaIK: ")); Serial.print(maxAttemptUs); Serial.println(F(" us"));
  Serial.print(F("At XYZ: "));
  Serial.print(maxAttemptX, 1); Serial.print(',');
  Serial.print(maxAttemptY, 1); Serial.print(',');
  Serial.println(maxAttemptZ, 1);
  Serial.println(F("Note: deltaIK only; moveToXYZ adds output/feedback overhead."));
}

void loop() {
  // One benchmark run at startup; leave the Nano idle afterwards.
}
