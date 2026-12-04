#pragma once
// Reusable seven-phase jerk-limited scalar distance profile.
// This module knows nothing about Cartesian coordinates or robot kinematics.
#include <Arduino.h>
#include <math.h>

struct DistanceSCurve {
  float distance;
  float duration;
  float phaseDuration[7];
  float phaseJerk[7];
};

void distanceSCurvePlan(DistanceSCurve &profile, float distance,
                        float vmax, float accel, float jerk) {
  profile.distance = distance;
  profile.duration = 0.0f;

  if (distance < 0.0001f) {
    for (byte i=0; i<7; i++) {
      profile.phaseDuration[i] = 0.0f;
      profile.phaseJerk[i] = 0.0f;
    }
    return;
  }

  if (vmax < 0.1f) vmax = 0.1f;
  if (accel < 1.0f) accel = 1.0f;
  if (jerk < 1.0f) jerk = 1.0f;

  float tjAccel = accel / jerk;
  float tjSpeed = sqrtf(vmax / jerk);
  float tjLimit = (tjAccel < tjSpeed) ? tjAccel : tjSpeed;
  float taToSpeed = vmax / (jerk * tjLimit) - tjLimit;
  if (taToSpeed < 0.0f) taToSpeed = 0.0f;

  float distanceToSpeed = vmax * (2.0f * tjLimit + taToSpeed);
  float tj, ta, tv;

  if (distance >= distanceToSpeed) {
    tj = tjLimit;
    ta = taToSpeed;
    tv = (distance - distanceToSpeed) / vmax;
  } else {
    float tjTri = cbrtf(distance / (2.0f * jerk));
    if (tjTri <= tjLimit) {
      tj = tjTri;
      ta = 0.0f;
    } else {
      tj = tjLimit;
      float q = distance / (jerk * tj);
      float discriminant = tj * tj + 4.0f * q;
      ta = (-3.0f * tj + sqrtf(discriminant)) * 0.5f;
      if (ta < 0.0f) ta = 0.0f;
    }
    tv = 0.0f;
  }

  profile.phaseDuration[0] = tj;
  profile.phaseDuration[1] = ta;
  profile.phaseDuration[2] = tj;
  profile.phaseDuration[3] = tv;
  profile.phaseDuration[4] = tj;
  profile.phaseDuration[5] = ta;
  profile.phaseDuration[6] = tj;

  profile.phaseJerk[0] = jerk;
  profile.phaseJerk[1] = 0.0f;
  profile.phaseJerk[2] = -jerk;
  profile.phaseJerk[3] = 0.0f;
  profile.phaseJerk[4] = -jerk;
  profile.phaseJerk[5] = 0.0f;
  profile.phaseJerk[6] = jerk;

  for (byte i=0; i<7; i++) profile.duration += profile.phaseDuration[i];
}

// Returns scalar distance travelled from the profile start.
// The caller maps this distance onto its own path geometry.
float distanceSCurveSample(const DistanceSCurve &profile, float elapsed) {
  if (profile.duration <= 0.0f || elapsed >= profile.duration)
    return profile.distance;
  if (elapsed < 0.0f) elapsed = 0.0f;

  float position = 0.0f;
  float velocity = 0.0f;
  float acceleration = 0.0f;
  float remaining = elapsed;

  for (byte i=0; i<7; i++) {
    float dt = profile.phaseDuration[i];
    if (remaining < dt) dt = remaining;
    if (dt > 0.0f) {
      float j = profile.phaseJerk[i];
      position += velocity*dt + 0.5f*acceleration*dt*dt
                  + (j*dt*dt*dt)/6.0f;
      velocity += acceleration*dt + 0.5f*j*dt*dt;
      acceleration += j*dt;
      remaining -= dt;
    }
    if (remaining <= 0.0f) break;
  }

  if (position < 0.0f) position = 0.0f;
  if (position > profile.distance) position = profile.distance;
  return position;
}
