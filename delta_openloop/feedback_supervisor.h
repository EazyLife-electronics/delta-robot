#pragma once
// =====================================================================
// MG996R feedback supervisor
// Reads the servo potentiometer taps and compares measured angle with
// the last commanded angle. The servo's internal controller remains in
// charge of positioning; this module is a monitor, not a competing PID.
// =====================================================================
#include <Arduino.h>
#include <math.h>
#include "config.h"
#include "feedback_config.h"

const byte FEEDBACK_WIPER_PIN[3] = {A0, A2, A4};
const byte FEEDBACK_REF_PIN[3] = {A1, A3, A5};
const char FEEDBACK_AXIS_NAME[3] = {'A', 'B', 'C'};

struct FeedbackAxis {
  float ratio;
  float filteredRatio;
  float measuredAngle;
  float commandedAngle;
  float errorDeg;
  int wiperRaw;
  int referenceRaw;
  unsigned long excessiveErrorSince;
  bool initialized;
  bool valid;
  bool warning;
  bool fault;
};

FeedbackAxis feedbackAxis[3];
unsigned long feedbackLastSampleMs = 0;
unsigned long feedbackLastReportMs = 0;
bool feedbackFaultLatched = false;

int feedbackReadAverage(byte pin) {
  unsigned long total = 0;
  for (byte i = 0; i < FEEDBACK_ADC_SAMPLES; i++) {
    total += analogRead(pin);
  }
  return (int)(total / FEEDBACK_ADC_SAMPLES);
}

bool feedbackCalibrationValid(byte axis) {
  float low = FEEDBACK_RATIO_AT_MIN_DEG[axis];
  float high = FEEDBACK_RATIO_AT_MAX_DEG[axis];
  return low > 0.02f && low < 0.98f &&
         high > 0.02f && high < 0.98f &&
         fabsf(high - low) > 0.03f;
}

void feedbackSetCommandedAngles(float a, float b, float c) {
  feedbackAxis[0].commandedAngle = a;
  feedbackAxis[1].commandedAngle = b;
  feedbackAxis[2].commandedAngle = c;
}

void feedbackBegin() {
#if ENABLE_SERVO_FEEDBACK
  analogReference(DEFAULT);
  Serial.println(F("MG996R feedback supervisor active (monitor-only)."));
#endif
}

void feedbackSampleAxis(byte i) {
  FeedbackAxis &f = feedbackAxis[i];
  f.wiperRaw = feedbackReadAverage(FEEDBACK_WIPER_PIN[i]);
  f.referenceRaw = feedbackReadAverage(FEEDBACK_REF_PIN[i]);

  if (f.referenceRaw <= 20 || f.wiperRaw < 2 ||
      f.wiperRaw > 1021 || !feedbackCalibrationValid(i)) {
    f.valid = false;
    f.warning = true;
    return;
  }

  f.ratio = (float)f.wiperRaw / (float)f.referenceRaw;
  if (f.ratio < 0.01f || f.ratio > 0.99f) {
    f.valid = false;
    f.warning = true;
    return;
  }

  if (!f.initialized) {
    f.filteredRatio = f.ratio;
    f.initialized = true;
  } else {
    f.filteredRatio += FEEDBACK_FILTER_ALPHA *
      (f.ratio - f.filteredRatio);
  }

  float lowRatio = FEEDBACK_RATIO_AT_MIN_DEG[i];
  float highRatio = FEEDBACK_RATIO_AT_MAX_DEG[i];
  float ratioSpan = highRatio - lowRatio;
  f.measuredAngle = SERVO_FEEDBACK_ANGLE_MIN_DEG +
    ((f.filteredRatio - lowRatio) / ratioSpan) *
    (SERVO_FEEDBACK_ANGLE_MAX_DEG - SERVO_FEEDBACK_ANGLE_MIN_DEG);

  f.valid = isfinite(f.measuredAngle) &&
    f.measuredAngle >= SERVO_FEEDBACK_ANGLE_MIN_DEG - 15.0f &&
    f.measuredAngle <= SERVO_FEEDBACK_ANGLE_MAX_DEG + 15.0f;

  if (!f.valid) {
    f.warning = true;
    return;
  }

  f.errorDeg = f.commandedAngle - f.measuredAngle;
  f.warning = fabsf(f.errorDeg) >= FEEDBACK_WARN_ERROR_DEG;

  if (fabsf(f.errorDeg) >= FEEDBACK_FAULT_ERROR_DEG) {
    if (f.excessiveErrorSince == 0) {
      f.excessiveErrorSince = millis();
    } else if (millis() - f.excessiveErrorSince >= FEEDBACK_FAULT_HOLD_MS) {
      f.fault = true;
      feedbackFaultLatched = true;
    }
  } else {
    f.excessiveErrorSince = 0;
  }
}

void feedbackReport() {
  Serial.println(F("FB axis raw/ref ratio angle target error status"));
  for (byte i = 0; i < 3; i++) {
    FeedbackAxis &f = feedbackAxis[i];
    Serial.print(FEEDBACK_AXIS_NAME[i]);
    Serial.print(' ');
    Serial.print(f.wiperRaw);
    Serial.print('/');
    Serial.print(f.referenceRaw);
    Serial.print(' ');
    Serial.print(f.filteredRatio, 4);
    Serial.print(' ');
    Serial.print(f.measuredAngle, 1);
    Serial.print(' ');
    Serial.print(f.commandedAngle, 1);
    Serial.print(' ');
    Serial.print(f.errorDeg, 1);
    Serial.print(' ');
    if (!f.valid) Serial.println(F("INVALID"));
    else if (f.fault) Serial.println(F("FAULT"));
    else if (f.warning) Serial.println(F("WARN"));
    else Serial.println(F("OK"));
  }
  if (feedbackFaultLatched) {
    Serial.println(F("FEEDBACK FAULT LATCHED - monitor only; inspect mechanism."));
  }
}

void feedbackUpdate() {
#if ENABLE_SERVO_FEEDBACK
  unsigned long now = millis();
  if (now - feedbackLastSampleMs >= FEEDBACK_SAMPLE_INTERVAL_MS) {
    feedbackLastSampleMs = now;
    for (byte i = 0; i < 3; i++) feedbackSampleAxis(i);
  }
  if (now - feedbackLastReportMs >= FEEDBACK_REPORT_INTERVAL_MS) {
    feedbackLastReportMs = now;
    feedbackReport();
  }
#endif
}
