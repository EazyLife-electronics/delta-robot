#pragma once
// Cartesian straight-line adapter around the reusable scalar distance S-curve.
// One scalar profile advances all XYZ coordinates by the same path fraction.
#include <Arduino.h>
#include <math.h>
#include "distance_scurve.h"

struct SmoothMove {
  float x0, y0, z0, x1, y1, z1;
  float dist;
  DistanceSCurve profile;
  unsigned long t0;
};
SmoothMove mv;

void motionPlan(float x0, float y0, float z0, float x1, float y1, float z1,
                float vmax, float accel, float jerk, unsigned long nowMs) {
  mv.x0=x0; mv.y0=y0; mv.z0=z0;
  mv.x1=x1; mv.y1=y1; mv.z1=z1;

  float dx=x1-x0, dy=y1-y0, dz=z1-z0;
  mv.dist=sqrtf(dx*dx+dy*dy+dz*dz);
  distanceSCurvePlan(mv.profile,mv.dist,vmax,accel,jerk);
  mv.t0=nowMs;
}

bool motionSample(float elapsed, float &x, float &y, float &z) {
  if (mv.profile.duration <= 0.0f || elapsed >= mv.profile.duration) {
    x=mv.x1; y=mv.y1; z=mv.z1;
    return true;
  }

  float position=distanceSCurveSample(mv.profile,elapsed);
  float s=(mv.dist > 0.0001f) ? position/mv.dist : 1.0f;
  if (s < 0.0f) s=0.0f;
  if (s > 1.0f) s=1.0f;

  x=mv.x0+(mv.x1-mv.x0)*s;
  y=mv.y0+(mv.y1-mv.y0)*s;
  z=mv.z0+(mv.z1-mv.z0)*s;
  return false;
}
