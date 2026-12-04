#pragma once
// Straight-line Cartesian move with a trapezoidal speed profile (accel / cruise / decel).
// Position is computed from elapsed TIME, so a late loop() never changes the speed,
// only the smoothness of that one tick.
#include <Arduino.h>
#include <math.h>

struct TrapMove {
  float x0, y0, z0, x1, y1, z1;   // start and end (mm)
  float ux, uy, uz;               // unit direction
  float dist, vpk, acc;           // mm, mm/s, mm/s^2
  float tAcc, tCruise, tTotal;    // seconds
  float dAcc;                     // distance covered while accelerating
  unsigned long t0;               // millis() at start
};
TrapMove mv;

void motionPlan(float x0, float y0, float z0, float x1, float y1, float z1,
                float vmax, float acc, unsigned long nowMs) {
  mv.x0 = x0; mv.y0 = y0; mv.z0 = z0;
  mv.x1 = x1; mv.y1 = y1; mv.z1 = z1;
  float dx = x1 - x0, dy = y1 - y0, dz = z1 - z0;
  mv.dist = sqrt(dx*dx + dy*dy + dz*dz);
  if (mv.dist > 0.0001f) { mv.ux = dx / mv.dist; mv.uy = dy / mv.dist; mv.uz = dz / mv.dist; }
  else                   { mv.ux = mv.uy = mv.uz = 0; }
  mv.acc = acc;
  if (mv.dist >= vmax * vmax / acc) {            // full trapezoid
    mv.vpk = vmax;
    mv.tAcc = vmax / acc;
    mv.dAcc = 0.5f * acc * mv.tAcc * mv.tAcc;
    mv.tCruise = (mv.dist - 2.0f * mv.dAcc) / vmax;
  } else {                                       // short move: triangle, never reaches vmax
    mv.vpk = sqrt(acc * mv.dist);
    mv.tAcc = mv.vpk / acc;
    mv.dAcc = 0.5f * acc * mv.tAcc * mv.tAcc;
    mv.tCruise = 0;
  }
  mv.tTotal = 2.0f * mv.tAcc + mv.tCruise;
  mv.t0 = nowMs;
}

// Position at time t (seconds since start). Returns true when the move is finished.
bool motionSample(float t, float &x, float &y, float &z) {
  if (t >= mv.tTotal) { x = mv.x1; y = mv.y1; z = mv.z1; return true; }
  float s;
  if (t < mv.tAcc) {
    s = 0.5f * mv.acc * t * t;
  } else if (t < mv.tAcc + mv.tCruise) {
    s = mv.dAcc + mv.vpk * (t - mv.tAcc);
  } else {
    float td = t - mv.tAcc - mv.tCruise;
    s = mv.dAcc + mv.vpk * mv.tCruise + mv.vpk * td - 0.5f * mv.acc * td * td;
  }
  if (s > mv.dist) s = mv.dist;
  if (s < 0) s = 0;
  x = mv.x0 + mv.ux * s;
  y = mv.y0 + mv.uy * s;
  z = mv.z0 + mv.uz * s;
  return false;
}
