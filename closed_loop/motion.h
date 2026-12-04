#pragma once
// Seven-phase, jerk-limited Cartesian point-to-point S-curve.
// One shared scalar path keeps X/Y/Z synchronized along a straight line.
// Velocity and acceleration are zero at both ends; jerk magnitude is bounded.
#include <Arduino.h>
#include <math.h>

struct SmoothMove {
  float x0, y0, z0, x1, y1, z1;
  float dist, duration;
  float phaseDuration[7];
  float phaseJerk[7];
  unsigned long t0;
};
SmoothMove mv;

void motionPlan(float x0, float y0, float z0, float x1, float y1, float z1,
                float vmax, float accel, float jerk, unsigned long nowMs) {
  mv.x0=x0; mv.y0=y0; mv.z0=z0;
  mv.x1=x1; mv.y1=y1; mv.z1=z1;

  float dx=x1-x0, dy=y1-y0, dz=z1-z0;
  mv.dist=sqrtf(dx*dx+dy*dy+dz*dz);
  mv.duration=0.0f;

  if (mv.dist < 0.0001f) {
    for (byte i=0; i<7; i++) {
      mv.phaseDuration[i]=0.0f;
      mv.phaseJerk[i]=0.0f;
    }
    mv.t0=nowMs;
    return;
  }

  if (vmax < 0.1f) vmax=0.1f;
  if (accel < 1.0f) accel=1.0f;
  if (jerk < 1.0f) jerk=1.0f;

  // The acceleration ramp cannot exceed either the acceleration or speed limit.
  float tjAccel=accel/jerk;
  float tjSpeed=sqrtf(vmax/jerk);
  float tjLimit=(tjAccel < tjSpeed) ? tjAccel : tjSpeed;
  float taToSpeed=vmax/(jerk*tjLimit)-tjLimit;
  if (taToSpeed < 0.0f) taToSpeed=0.0f;

  // Distance needed to reach vmax and then mirror the acceleration ramp.
  float distanceToSpeed=vmax*(2.0f*tjLimit+taToSpeed);
  float tj, ta, tv;

  if (mv.dist >= distanceToSpeed) {
    tj=tjLimit;
    ta=taToSpeed;
    tv=(mv.dist-distanceToSpeed)/vmax;
  } else {
    // Short move: remove cruise. Use a triangular jerk profile if possible.
    float tjTri=cbrtf(mv.dist/(2.0f*jerk));
    if (tjTri <= tjLimit) {
      tj=tjTri;
      ta=0.0f;
    } else {
      // Reach the acceleration limit, then solve distance for the constant-
      // acceleration portion. D = J*tj*(ta+tj)*(ta+2*tj).
      tj=tjLimit;
      float q=mv.dist/(jerk*tj);
      float discriminant=tj*tj+4.0f*q;
      ta=(-3.0f*tj+sqrtf(discriminant))*0.5f;
      if (ta < 0.0f) ta=0.0f;
    }
    tv=0.0f;
  }

  // Standard symmetric seven-phase sequence: +J, 0, -J, 0, -J, 0, +J.
  mv.phaseDuration[0]=tj;
  mv.phaseDuration[1]=ta;
  mv.phaseDuration[2]=tj;
  mv.phaseDuration[3]=tv;
  mv.phaseDuration[4]=tj;
  mv.phaseDuration[5]=ta;
  mv.phaseDuration[6]=tj;

  mv.phaseJerk[0]=jerk;
  mv.phaseJerk[1]=0.0f;
  mv.phaseJerk[2]=-jerk;
  mv.phaseJerk[3]=0.0f;
  mv.phaseJerk[4]=-jerk;
  mv.phaseJerk[5]=0.0f;
  mv.phaseJerk[6]=jerk;

  for (byte i=0; i<7; i++) mv.duration+=mv.phaseDuration[i];
  mv.t0=nowMs;
}

bool motionSample(float elapsed, float &x, float &y, float &z) {
  if (mv.duration <= 0.0f || elapsed >= mv.duration) {
    x=mv.x1; y=mv.y1; z=mv.z1;
    return true;
  }
  if (elapsed < 0.0f) elapsed=0.0f;

  // Integrate the active constant-jerk phases from rest. Seven phases are
  // inexpensive to evaluate on the Nano and avoid floating lookup tables.
  float position=0.0f;
  float velocity=0.0f;
  float acceleration=0.0f;
  float remaining=elapsed;

  for (byte i=0; i<7; i++) {
    float dt=mv.phaseDuration[i];
    if (remaining < dt) dt=remaining;
    if (dt > 0.0f) {
      float j=mv.phaseJerk[i];
      position += velocity*dt + 0.5f*acceleration*dt*dt
                  + (j*dt*dt*dt)/6.0f;
      velocity += acceleration*dt + 0.5f*j*dt*dt;
      acceleration += j*dt;
      remaining -= dt;
    }
    if (remaining <= 0.0f) break;
  }

  float s=position/mv.dist;
  if (s < 0.0f) s=0.0f;
  if (s > 1.0f) s=1.0f;

  x=mv.x0+(mv.x1-mv.x0)*s;
  y=mv.y0+(mv.y1-mv.y0)*s;
  z=mv.z0+(mv.z1-mv.z0)*s;
  return false;
}
