#pragma once
// =====================================================================
// Delta MG996R feedback configuration
// =====================================================================
// Feedback pins are analog taps from each servo's internal potentiometer.
// A4/A5 are shared with I2C: keep ENABLE_LCD=0 when feedback is enabled.
//
// IMPORTANT: Do not enable feedback supervision until each axis has been
// calibrated with tools/calibrate_feedback and the values below replaced.

#define ENABLE_SERVO_FEEDBACK 0

// Ratio readings recorded at the two known safe servo-angle endpoints.
// Replace all six values with measured ratios before enabling feedback.
// The first value corresponds to SERVO_FEEDBACK_ANGLE_MIN_DEG and the
// second to SERVO_FEEDBACK_ANGLE_MAX_DEG.
const float FEEDBACK_RATIO_AT_MIN_DEG[3] = {0.0f, 0.0f, 0.0f};
const float FEEDBACK_RATIO_AT_MAX_DEG[3] = {0.0f, 0.0f, 0.0f};

const float SERVO_FEEDBACK_ANGLE_MIN_DEG = 10.0f;
const float SERVO_FEEDBACK_ANGLE_MAX_DEG = 170.0f;

// Supervisory thresholds; these report tracking quality only.
// They do not fight or replace the MG996R's internal position controller.
const float FEEDBACK_WARN_ERROR_DEG = 5.0f;
const float FEEDBACK_FAULT_ERROR_DEG = 15.0f;
const unsigned long FEEDBACK_FAULT_HOLD_MS = 500;
const unsigned long FEEDBACK_SAMPLE_INTERVAL_MS = 10;
const unsigned long FEEDBACK_REPORT_INTERVAL_MS = 500;
const float FEEDBACK_FILTER_ALPHA = 0.20f;
const byte FEEDBACK_ADC_SAMPLES = 4;
