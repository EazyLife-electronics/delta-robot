#pragma once
// Jerk-limited Cartesian point-to-point motion using a quintic smoothstep.
// Shared scalar path parameter keeps X/Y/Z synchronized and gives zero
// velocity and acceleration at both ends of every segment.
#include <Arduino.h>
#include <math.h>

struct SmoothMove {
  float x0, y0, z0, x1, y1, z1;
  float dist, duration;
  unsigned long t0;
};
SmoothMove mv;

void motionPlan(float x0, float y0, float z0, float x1, float y1, float z1,
                float vmax, float accel, unsigned long nowMs) {
  mv.x0=x0; mv.y0=y0; mv.z0=z0;
  mv.x1=x1; mv.y1=y1; mv.z1=z1;
  float dx=x1-x0, dy=y1-y0, dz=z1-z0;
  mv.dist=sqrtf(dx*dx+dy*dy+dz*dz);
  if (mv.dist < 0.0001f) mv.duration=0.0f;
  else {
    if (vmax < 0.1f) vmax=0.1f;
    if (accel < 1.0f) accel=1.0f;
    // For quintic smoothstep: max(ds/du)=1.875 and max(|d2s/du2|)=5.7735.
    float tVelocity=1.875f*mv.dist/vmax;
    float tAcceleration=sqrtf(5.7735f*mv.dist/accel);
    mv.duration=max(tVelocity,tAcceleration);
  }
  mv.t0=nowMs;
}

bool motionSample(float elapsed, float &x, float &y, float &z) {
  if (mv.duration <= 0.0f || elapsed >= mv.duration) {
    x=mv.x1; y=mv.y1; z=mv.z1; return true;
  }
  if (elapsed < 0.0f) elapsed=0.0f;
  float u=elapsed/mv.duration;
  float u2=u*u, u3=u2*u, u4=u3*u, u5=u4*u;
  float s=10.0f*u3-15.0f*u4+6.0f*u5;
  x=mv.x0+(mv.x1-mv.x0)*s;
  y=mv.y0+(mv.y1-mv.y0)*s;
  z=mv.z0+(mv.z1-mv.z0)*s;
  return false;
}
