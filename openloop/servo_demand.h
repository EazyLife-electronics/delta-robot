#pragma once
// Estimates commanded joint-space velocity, acceleration and jerk.
// These are command-demand estimates from IK setpoints, not measured shaft motion.
#include <Arduino.h>
#include <math.h>
#include "config.h"

#if !DEBUG_DEMAND
// Monitoring compiled out: no Serial, no RAM, no per-move cost.
inline void servoDemandReset() {}
inline void servoDemandUpdate(float, float, float, unsigned long) {}
inline void servoDemandReport() {}
#else

struct ServoDemandAxis {
  float previousAngle;
  float previousVelocity;
  float previousAcceleration;
  float peakVelocity;
  float peakAcceleration;
  float peakJerk;
};

ServoDemandAxis servoDemandAxis[3];
unsigned long servoDemandPreviousMs = 0;
bool servoDemandHasPrevious = false;
byte servoDemandSamples = 0;

void servoDemandReset() {
  for (byte i=0; i<3; i++) {
    servoDemandAxis[i].previousAngle=0.0f;
    servoDemandAxis[i].previousVelocity=0.0f;
    servoDemandAxis[i].previousAcceleration=0.0f;
    servoDemandAxis[i].peakVelocity=0.0f;
    servoDemandAxis[i].peakAcceleration=0.0f;
    servoDemandAxis[i].peakJerk=0.0f;
  }
  servoDemandPreviousMs=0;
  servoDemandHasPrevious=false;
  servoDemandSamples=0;
}

void servoDemandUpdate(float a, float b, float c, unsigned long nowMs) {
  float angle[3]={a,b,c};
  if (!servoDemandHasPrevious) {
    for (byte i=0; i<3; i++) servoDemandAxis[i].previousAngle=angle[i];
    servoDemandPreviousMs=nowMs;
    servoDemandHasPrevious=true;
    servoDemandSamples=1;
    return;
  }

  unsigned long elapsedMs=nowMs-servoDemandPreviousMs;
  if (elapsedMs == 0) return;
  float dt=(float)elapsedMs/1000.0f;

  for (byte i=0; i<3; i++) {
    ServoDemandAxis &axis=servoDemandAxis[i];
    float velocity=(angle[i]-axis.previousAngle)/dt;
    float acceleration=(velocity-axis.previousVelocity)/dt;
    float jerk=(acceleration-axis.previousAcceleration)/dt;

    if (fabsf(velocity)>axis.peakVelocity) axis.peakVelocity=fabsf(velocity);
    if (servoDemandSamples>=2 && fabsf(acceleration)>axis.peakAcceleration)
      axis.peakAcceleration=fabsf(acceleration);
    if (servoDemandSamples>=3 && fabsf(jerk)>axis.peakJerk)
      axis.peakJerk=fabsf(jerk);

    axis.previousAngle=angle[i];
    axis.previousVelocity=velocity;
    axis.previousAcceleration=acceleration;
  }

  servoDemandPreviousMs=nowMs;
  if (servoDemandSamples<255) servoDemandSamples++;
}

void servoDemandReport() {
  if (servoDemandSamples<2) return;
  Serial.println(F("JOINT DEMAND PEAKS (command estimate):"));
  for (byte i=0; i<3; i++) {
    Serial.print((char)('A'+i));
    Serial.print(F(" V="));
    Serial.print(servoDemandAxis[i].peakVelocity,1);
    Serial.print(F(" deg/s A="));
    Serial.print(servoDemandAxis[i].peakAcceleration,1);
    Serial.print(F(" deg/s2 J="));
    Serial.print(servoDemandAxis[i].peakJerk,1);
    Serial.println(F(" deg/s3"));
  }
  Serial.println(F("--"));
}
#endif  // DEBUG_DEMAND
