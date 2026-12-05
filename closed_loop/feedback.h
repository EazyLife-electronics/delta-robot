#pragma once
/*
  Delta MG996R feedback supervisor foundation.

  This module is intentionally monitor-only. It does NOT generate servo
  commands and does NOT fight the MG996R's internal position controller.

  Call feedbackBegin() once in setup(), then feedbackUpdate(millis()) from
  loop(). After each axis is calibrated, call feedbackSetTarget(axis, angle)
  whenever a new IK servo target is issued.

  Calibration values are feedback ratios measured at the two safe mechanical
  endpoints. Do not enable an axis until its values have been measured.
*/

#include <Arduino.h>
#include <math.h>
#include "config.h"

const byte FEEDBACK_AXIS_COUNT = 3;
// A6/A7 are analog-input-only on the classic ATmega328P Nano; that is
// exactly what these feedback channels need. A4/A5 remain free for I2C.
const byte FEEDBACK_A_PIN[3] = { A0, A2, A6 }; // potentiometer wiper
const byte FEEDBACK_REF_PIN[3] = { A1, A3, A7 }; // potentiometer reference

// Tune only after collecting real sensor measurements.
const unsigned long FEEDBACK_SAMPLE_MS = 10;   // 100 Hz
const byte FEEDBACK_FILTER_SHIFT = 2;           // 1/4 new + 3/4 previous
const float FEEDBACK_WARNING_DEG = 8.0f;
const float FEEDBACK_FAULT_DEG = 15.0f;
const unsigned long FEEDBACK_TARGET_SETTLE_MS = 400;
const float FEEDBACK_TARGET_CHANGE_DEG = 0.01f; // reset settling clock for slow per-tick setpoint changes
const unsigned long FEEDBACK_FAULT_CONFIRM_MS = 500;
const unsigned long FEEDBACK_STARTUP_GRACE_MS = 700;
const unsigned long FEEDBACK_REPORT_MS = 1000;
const unsigned long FEEDBACK_ARRIVAL_TIMEOUT_MS = 3000;
const byte FEEDBACK_LAG_CONFIRM_SAMPLES = 8; // roughly 240 ms per axis

const byte FEEDBACK_UNCALIBRATED = 0;
const byte FEEDBACK_OK = 1;
const byte FEEDBACK_WARNING = 2;
const byte FEEDBACK_FAULT = 3;
const byte FEEDBACK_SENSOR_ERROR = 4;
const byte FEEDBACK_SETTLING = 5;

// Conservative advice codes; none of these directly changes servo commands.
const byte FEEDBACK_RESPONSE_NORMAL = 0;
const byte FEEDBACK_RESPONSE_OBSERVE_LAG = 1;
const byte FEEDBACK_RESPONSE_WAIT = 2;
const byte FEEDBACK_RESPONSE_STOP_SENSOR = 3;
const byte FEEDBACK_RESPONSE_STOP_TRACKING = 4;

const byte FEEDBACK_GROUP_OPEN_LOOP = 0;
const byte FEEDBACK_GROUP_CONTINUE = 1;
const byte FEEDBACK_GROUP_HOLD = 2;
const byte FEEDBACK_GROUP_STOP_SENSOR = 3;
const byte FEEDBACK_GROUP_STOP_TRACKING = 4;

struct FeedbackCalibration {
  float ratioAtMin;
  float ratioAtMax;
  float angleAtMin;
  float angleAtMax;
  float ratioAtMid;
  float angleAtMid;
  bool hasMid;
  bool enabled;
};

struct FeedbackAxis {
  int wiperRaw;
  int referenceRaw;
  float ratio;
  float filteredRatio;
  float measuredAngle;
  float targetAngle;
  float errorDeg;
  float peakTrackingError;
  byte lagSampleCount;
  byte lagDirectionSamples;
  int8_t lagDirection;
  bool persistentLag;
  unsigned long errorSinceMs;
  unsigned long targetChangedMs;
  bool hasSample;
  bool sampleAttempted;
  bool hasTarget;
  byte status;
};

FeedbackCalibration feedbackCalibration[3] = {
  { 0.0f, 0.0f, 10.0f, 170.0f, 0.0f, 0.0f, false, false },
  { 0.0f, 0.0f, 10.0f, 170.0f, 0.0f, 0.0f, false, false },
  { 0.0f, 0.0f, 10.0f, 170.0f, 0.0f, 0.0f, false, false }
};

FeedbackAxis feedbackAxis[3];

byte feedbackGetResponse(byte axis);
unsigned long feedbackLastSampleMs = 0;
unsigned long feedbackStartedMs = 0;
unsigned long feedbackLastReportMs = 0;

void feedbackBegin(unsigned long nowMs) {
  feedbackStartedMs = nowMs;
  feedbackLastSampleMs = nowMs;
  for (byte i = 0; i < FEEDBACK_AXIS_COUNT; i++) {
    feedbackAxis[i].status = feedbackCalibration[i].enabled
      ? FEEDBACK_SENSOR_ERROR : FEEDBACK_UNCALIBRATED;
    feedbackAxis[i].hasSample = false;
    feedbackAxis[i].sampleAttempted = false;
    feedbackAxis[i].hasTarget = false;
    feedbackAxis[i].errorSinceMs = 0;
    feedbackAxis[i].peakTrackingError = 0.0f;
    feedbackAxis[i].lagSampleCount = 0;
    feedbackAxis[i].lagDirectionSamples = 0;
    feedbackAxis[i].lagDirection = 0;
    feedbackAxis[i].persistentLag = false;
    feedbackAxis[i].targetChangedMs = nowMs;
  }
}

// Replace calibration only with measured endpoint ratios.
bool feedbackConfigureAxis(byte axis, float ratioAtMin, float ratioAtMax,
                           float angleAtMin, float angleAtMax) {
  if (axis >= FEEDBACK_AXIS_COUNT) return false;
  if (ratioAtMin < 0.02f || ratioAtMin > 0.98f ||
      ratioAtMax < 0.02f || ratioAtMax > 0.98f) return false;
  if (fabs(ratioAtMax - ratioAtMin) < 0.05f) return false;
  if (angleAtMax <= angleAtMin) return false;

  feedbackCalibration[axis].ratioAtMin = ratioAtMin;
  feedbackCalibration[axis].ratioAtMax = ratioAtMax;
  feedbackCalibration[axis].angleAtMin = angleAtMin;
  feedbackCalibration[axis].angleAtMax = angleAtMax;
  feedbackCalibration[axis].hasMid = false;
  feedbackCalibration[axis].enabled = true;
  feedbackAxis[axis].status = FEEDBACK_SETTLING;
  feedbackAxis[axis].hasSample = false;
  feedbackAxis[axis].sampleAttempted = false;
  return true;
}

// Three-point piecewise-linear calibration compensates for modest
// potentiometer/servo-angle nonlinearity without adding a heavy lookup table.
bool feedbackConfigureAxis3Point(byte axis,
                                 float ratioAtMin, float ratioAtMid, float ratioAtMax,
                                 float angleAtMin, float angleAtMid, float angleAtMax) {
  if (axis >= FEEDBACK_AXIS_COUNT) return false;

  // Validate every point before changing the active calibration. A rejected
  // update must never disable or overwrite a previously working mapping.
  if (ratioAtMin < 0.02f || ratioAtMin > 0.98f ||
      ratioAtMax < 0.02f || ratioAtMax > 0.98f ||
      fabsf(ratioAtMax - ratioAtMin) < 0.05f ||
      angleAtMax <= angleAtMin) return false;

  float ratioLow = ratioAtMin < ratioAtMax ? ratioAtMin : ratioAtMax;
  float ratioHigh = ratioAtMin > ratioAtMax ? ratioAtMin : ratioAtMax;
  if (ratioAtMid <= ratioLow || ratioAtMid >= ratioHigh ||
      angleAtMid <= angleAtMin || angleAtMid >= angleAtMax) return false;

  // Endpoint validation is now guaranteed to pass, so commit the new mapping.
  if (!feedbackConfigureAxis(axis, ratioAtMin, ratioAtMax, angleAtMin, angleAtMax))
    return false;

  feedbackCalibration[axis].ratioAtMid = ratioAtMid;
  feedbackCalibration[axis].angleAtMid = angleAtMid;
  feedbackCalibration[axis].hasMid = true;
  return true;
}

void feedbackSetTarget(byte axis, float targetAngle) {
  if (axis >= FEEDBACK_AXIS_COUNT) return;
  FeedbackAxis &fb = feedbackAxis[axis];
  if (!fb.hasTarget || fabsf(fb.targetAngle - targetAngle) >= FEEDBACK_TARGET_CHANGE_DEG) {
    fb.targetChangedMs = millis();
    fb.errorSinceMs = 0;
  }
  fb.targetAngle = targetAngle;
  fb.hasTarget = true;
}

float feedbackRatioToAngle(byte axis, float ratio) {
  FeedbackCalibration &cal = feedbackCalibration[axis];

  // Use the closest calibrated segment. This also extrapolates using the
  // nearest segment if a reading briefly falls just outside its endpoints.
  if (cal.hasMid) {
    bool increasing = cal.ratioAtMax > cal.ratioAtMin;
    bool beforeMid = increasing ? ratio <= cal.ratioAtMid
                                : ratio >= cal.ratioAtMid;
    if (beforeMid) {
      float fraction = (ratio - cal.ratioAtMin) /
                       (cal.ratioAtMid - cal.ratioAtMin);
      return cal.angleAtMin + fraction * (cal.angleAtMid - cal.angleAtMin);
    }
    float fraction = (ratio - cal.ratioAtMid) /
                     (cal.ratioAtMax - cal.ratioAtMid);
    return cal.angleAtMid + fraction * (cal.angleAtMax - cal.angleAtMid);
  }

  float fraction = (ratio - cal.ratioAtMin) /
                   (cal.ratioAtMax - cal.ratioAtMin);
  return cal.angleAtMin + fraction * (cal.angleAtMax - cal.angleAtMin);
}

void feedbackSampleAxis(byte axis) {
  FeedbackAxis &fb = feedbackAxis[axis];
  fb.sampleAttempted = true;
  fb.wiperRaw = analogRead(FEEDBACK_A_PIN[axis]);
  fb.referenceRaw = analogRead(FEEDBACK_REF_PIN[axis]);

  if (fb.referenceRaw < 40 || fb.wiperRaw < 2 || fb.wiperRaw > 1021) {
    fb.status = feedbackCalibration[axis].enabled
      ? FEEDBACK_SENSOR_ERROR : FEEDBACK_UNCALIBRATED;
    fb.hasSample = false;
    fb.errorSinceMs = 0;
    return;
  }

  fb.ratio = (float)fb.wiperRaw / (float)fb.referenceRaw;

  // A valid potentiometer wiper should remain between its reference rails.
  if (fb.ratio < 0.01f || fb.ratio > 0.99f) {
    fb.status = feedbackCalibration[axis].enabled
      ? FEEDBACK_SENSOR_ERROR : FEEDBACK_UNCALIBRATED;
    fb.hasSample = false;
    fb.errorSinceMs = 0;
    return;
  }

  if (!fb.hasSample) {
    fb.filteredRatio = fb.ratio;
    fb.hasSample = true;
  } else {
    fb.filteredRatio += (fb.ratio - fb.filteredRatio) /
                        (float)(1 << FEEDBACK_FILTER_SHIFT);
  }

  if (!feedbackCalibration[axis].enabled) {
    fb.status = FEEDBACK_UNCALIBRATED;
    return;
  }

  fb.measuredAngle = feedbackRatioToAngle(axis, fb.filteredRatio);
  if (fb.measuredAngle < -20.0f || fb.measuredAngle > 200.0f) {
    fb.status = FEEDBACK_SENSOR_ERROR;
    return;
  }

  if (!fb.hasTarget) {
    fb.status = FEEDBACK_OK;
    return;
  }

  // Keep a live tracking-error estimate available during motion. The status
  // classifier below still waits for the commanded target to settle.
  fb.errorDeg = fb.targetAngle - fb.measuredAngle;

  // Observe persistent, same-direction following lag without changing servo
  // commands. This is diagnostic evidence only, not a correction request.
  float liveAbsError = fabsf(fb.errorDeg);
  if (liveAbsError > FEEDBACK_WARNING_DEG) {
    int8_t direction = (fb.errorDeg >= 0.0f) ? 1 : -1;
    if (fb.lagDirection != direction) {
      fb.lagDirection = direction;
      fb.lagSampleCount = 1;
      fb.lagDirectionSamples = 1;
      fb.peakTrackingError = liveAbsError;
    } else {
      if (fb.lagSampleCount < 255) fb.lagSampleCount++;
      if (fb.lagDirectionSamples < 255) fb.lagDirectionSamples++;
      if (liveAbsError > fb.peakTrackingError) fb.peakTrackingError = liveAbsError;
    }
    fb.persistentLag = fb.lagSampleCount >= FEEDBACK_LAG_CONFIRM_SAMPLES;
  } else {
    fb.lagSampleCount = 0;
    fb.lagDirectionSamples = 0;
    fb.lagDirection = 0;
    fb.peakTrackingError = liveAbsError;
    fb.persistentLag = false;
  }

  // Ignore transient tracking lag while the commanded trajectory is moving.
  // Evaluate following error only after this axis' target has settled.
  if (millis() - fb.targetChangedMs < FEEDBACK_TARGET_SETTLE_MS) {
    fb.status = FEEDBACK_SETTLING;
    fb.errorSinceMs = 0;
    return;
  }

  float absError = fabsf(fb.errorDeg);

  if (absError <= FEEDBACK_WARNING_DEG) {
    fb.status = FEEDBACK_OK;
    fb.errorSinceMs = 0;
  } else if (absError <= FEEDBACK_FAULT_DEG) {
    fb.status = FEEDBACK_WARNING;
    fb.errorSinceMs = 0;
  } else {
    unsigned long now = millis();
    if (fb.errorSinceMs == 0) fb.errorSinceMs = now;
    if (now - fb.errorSinceMs >= FEEDBACK_FAULT_CONFIRM_MS &&
        now - feedbackStartedMs >= FEEDBACK_STARTUP_GRACE_MS) {
      fb.status = FEEDBACK_FAULT;
    } else {
      fb.status = FEEDBACK_WARNING;
    }
  }
}

// Print one compact diagnostic snapshot per second.
void feedbackPrintDiagnostics() {
  Serial.println(F("FB axis raw/ref angle target error status"));
  for (byte i = 0; i < FEEDBACK_AXIS_COUNT; i++) {
    FeedbackAxis &fb = feedbackAxis[i];
    Serial.print((char)('A' + i));
    Serial.print(' ');
    Serial.print(fb.wiperRaw);
    Serial.print('/');
    Serial.print(fb.referenceRaw);
    Serial.print(' ');
    if (fb.hasSample && feedbackCalibration[i].enabled) {
      Serial.print(fb.measuredAngle, 1);
    } else {
      Serial.print(F("--"));
    }
    Serial.print(' ');
    if (fb.hasTarget) Serial.print(fb.targetAngle, 1);
    else Serial.print(F("--"));
    Serial.print(' ');
    if (fb.hasTarget && fb.hasSample && feedbackCalibration[i].enabled)
      Serial.print(fb.errorDeg, 1);
    else Serial.print(F("--"));
    Serial.print(' ');
    if (fb.persistentLag) Serial.print(F("LAGGING/"));
    switch (fb.status) {
      case FEEDBACK_OK: Serial.println(F("OK")); break;
      case FEEDBACK_WARNING: Serial.println(F("WARNING")); break;
      case FEEDBACK_FAULT: Serial.println(F("FAULT")); break;
      case FEEDBACK_SENSOR_ERROR: Serial.println(F("SENSOR_ERROR")); break;
      case FEEDBACK_SETTLING: Serial.println(F("SETTLING")); break;
      default: Serial.println(F("UNCALIBRATED")); break;
    }

    Serial.print(F("  ACTION:"));
    switch (feedbackGetResponse(i)) {
      case FEEDBACK_RESPONSE_OBSERVE_LAG: Serial.println(F("OBSERVE_LAG")); break;
      case FEEDBACK_RESPONSE_WAIT: Serial.println(F("WAIT_FOR_SETTLE")); break;
      case FEEDBACK_RESPONSE_STOP_SENSOR: Serial.println(F("STOP_SENSOR")); break;
      case FEEDBACK_RESPONSE_STOP_TRACKING: Serial.println(F("STOP_TRACKING")); break;
      default: Serial.println(F("NORMAL")); break;
    }
  }
}

// Nonblocking update. Returns true when a new feedback sample was taken.
bool feedbackUpdate(unsigned long nowMs) {
  bool sampled = false;
  if (nowMs - feedbackLastSampleMs >= FEEDBACK_SAMPLE_MS) {
    feedbackLastSampleMs = nowMs;

    // Sample one axis per call to spread ADC work across loop iterations.
    static byte nextAxis = 0;
    feedbackSampleAxis(nextAxis);
    nextAxis++;
    sampled = true;
    if (nextAxis >= FEEDBACK_AXIS_COUNT) nextAxis = 0;
  }

#if DEBUG_FEEDBACK
  if (nowMs - feedbackLastReportMs >= FEEDBACK_REPORT_MS) {
    feedbackLastReportMs = nowMs;
    feedbackPrintDiagnostics();
  }
#endif
  return sampled;
}

bool feedbackAllAxesCalibrated() {
  for (byte i = 0; i < FEEDBACK_AXIS_COUNT; i++) {
    if (!feedbackCalibration[i].enabled) return false;
  }
  return true;
}

float feedbackMaxTrackingError(byte &worstAxis) {
  float maximum = 0.0f;
  worstAxis = 0;
  for (byte i = 0; i < FEEDBACK_AXIS_COUNT; i++) {
    if (!feedbackCalibration[i].enabled || !feedbackAxis[i].hasSample ||
        !feedbackAxis[i].hasTarget) continue;
    float error = fabsf(feedbackAxis[i].errorDeg);
    if (error > maximum) {
      maximum = error;
      worstAxis = i;
    }
  }
  return maximum;
}

bool feedbackAllAxesHaveTargets() {
  for (byte i = 0; i < FEEDBACK_AXIS_COUNT; i++) {
    if (!feedbackAxis[i].hasTarget) return false;
  }
  return true;
}

bool feedbackAllAxesInTolerance() {
  if (!feedbackAllAxesCalibrated() || !feedbackAllAxesHaveTargets()) return false;
  for (byte i = 0; i < FEEDBACK_AXIS_COUNT; i++) {
    if (!feedbackCalibration[i].enabled ||
        !feedbackAxis[i].hasSample ||
        !feedbackAxis[i].hasTarget ||
        feedbackAxis[i].status != FEEDBACK_OK) return false;
  }
  return true;
}

int8_t feedbackFaultAxis() {
  for (byte i = 0; i < FEEDBACK_AXIS_COUNT; i++) {
    if (feedbackCalibration[i].enabled &&
        (feedbackAxis[i].status == FEEDBACK_FAULT ||
         (feedbackAxis[i].status == FEEDBACK_SENSOR_ERROR &&
          feedbackAxis[i].sampleAttempted))) return (int8_t)i;
  }
  return -1;
}

bool feedbackAnyAxisFault() {
  return feedbackFaultAxis() >= 0;
}

byte feedbackGetStatus(byte axis) {
  if (axis >= FEEDBACK_AXIS_COUNT) return FEEDBACK_SENSOR_ERROR;
  return feedbackAxis[axis].status;
}

float feedbackGetError(byte axis) {
  if (axis >= FEEDBACK_AXIS_COUNT || !feedbackAxis[axis].hasSample) return 0.0f;
  return feedbackAxis[axis].errorDeg;
}

bool feedbackAxisHasPersistentLag(byte axis) {
  if (axis >= FEEDBACK_AXIS_COUNT) return false;
  return feedbackCalibration[axis].enabled &&
         feedbackAxis[axis].hasSample &&
         feedbackAxis[axis].persistentLag;
}

float feedbackAxisPeakLag(byte axis) {
  if (axis >= FEEDBACK_AXIS_COUNT) return 0.0f;
  return feedbackAxis[axis].peakTrackingError;
}



// Map feedback state to conservative advice for the motion manager.
// This function is diagnostic only: it never changes servo pulses.
byte feedbackGetResponse(byte axis) {
  if (axis >= FEEDBACK_AXIS_COUNT) return FEEDBACK_RESPONSE_STOP_SENSOR;
  FeedbackAxis &fb = feedbackAxis[axis];
  if (!feedbackCalibration[axis].enabled) return FEEDBACK_RESPONSE_NORMAL;
  if (fb.status == FEEDBACK_SENSOR_ERROR) return FEEDBACK_RESPONSE_STOP_SENSOR;
  if (fb.status == FEEDBACK_FAULT) return FEEDBACK_RESPONSE_STOP_TRACKING;
  if (fb.status == FEEDBACK_WARNING) return FEEDBACK_RESPONSE_WAIT;
  if (fb.persistentLag) return FEEDBACK_RESPONSE_OBSERVE_LAG;
  if (fb.status == FEEDBACK_SETTLING) return FEEDBACK_RESPONSE_WAIT;
  return FEEDBACK_RESPONSE_NORMAL;
}


// Group-level recovery decision for synchronized Delta motion.
// OPEN_LOOP means feedback is not fully calibrated; retain legacy timing.
// HOLD means keep the current waypoint active and allow natural settling.
// STOP decisions are handled by the existing safety supervisor.
byte feedbackGetGroupAction() {
  if (!feedbackAllAxesCalibrated() || !feedbackAllAxesHaveTargets())
    return FEEDBACK_GROUP_OPEN_LOOP;

  bool needsHold = false;
  for (byte i = 0; i < FEEDBACK_AXIS_COUNT; i++) {
    byte status = feedbackAxis[i].status;
    if (status == FEEDBACK_SENSOR_ERROR) return FEEDBACK_GROUP_STOP_SENSOR;
    if (status == FEEDBACK_FAULT) return FEEDBACK_GROUP_STOP_TRACKING;
    if (status == FEEDBACK_WARNING || status == FEEDBACK_SETTLING ||
        feedbackAxis[i].persistentLag) needsHold = true;
    if (!feedbackAxis[i].hasSample) needsHold = true;
  }

  return needsHold ? FEEDBACK_GROUP_HOLD : FEEDBACK_GROUP_CONTINUE;
}
