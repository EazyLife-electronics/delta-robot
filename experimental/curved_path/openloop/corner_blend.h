#pragma once
// Conservative quadratic corner-fillet geometry.
// Geometry screening only: playback does not call this module yet.
// Runtime moveToXYZ() checks remain mandatory during any future execution.
#include <Arduino.h>
#include <math.h>

struct CornerBlend {
  float entryX, entryY, entryZ;
  float controlX, controlY, controlZ;
  float exitX, exitY, exitZ;
  float trimDistance;
  float estimatedLength;
  bool valid;
};

bool cornerBlendBuild(float px, float py, float pz,
                      float cx, float cy, float cz,
                      float nx, float ny, float nz,
                      float trimDistance, CornerBlend &blend) {
  blend.valid = false;
  blend.estimatedLength = 0.0f;
  if (trimDistance <= 0.0f) return false;

  float inX=cx-px, inY=cy-py, inZ=cz-pz;
  float outX=nx-cx, outY=ny-cy, outZ=nz-cz;
  float inLength=sqrtf(inX*inX+inY*inY+inZ*inZ);
  float outLength=sqrtf(outX*outX+outY*outY+outZ*outZ);
  if (inLength < 0.5f || outLength < 0.5f) return false;
  if (trimDistance >= inLength*0.5f || trimDistance >= outLength*0.5f) return false;

  inX/=inLength; inY/=inLength; inZ/=inLength;
  outX/=outLength; outY/=outLength; outZ/=outLength;
  float directionDot=inX*outX+inY*outY+inZ*outZ;
  if (directionDot > 0.9995f || directionDot < -0.98f) return false;

  blend.entryX=cx-inX*trimDistance;
  blend.entryY=cy-inY*trimDistance;
  blend.entryZ=cz-inZ*trimDistance;
  blend.controlX=cx; blend.controlY=cy; blend.controlZ=cz;
  blend.exitX=cx+outX*trimDistance;
  blend.exitY=cy+outY*trimDistance;
  blend.exitZ=cz+outZ*trimDistance;
  blend.trimDistance=trimDistance;

  // Eight intervals screen the curve. This is not a proof of continuous
  // reachability; the runtime IK check must still guard every commanded point.
  float lastX=blend.entryX, lastY=blend.entryY, lastZ=blend.entryZ;
  float length=0.0f;
  for (byte i=0; i<=8; i++) {
    float t=(float)i/8.0f, q=1.0f-t;
    float x=q*q*blend.entryX+2.0f*q*t*blend.controlX+t*t*blend.exitX;
    float y=q*q*blend.entryY+2.0f*q*t*blend.controlY+t*t*blend.exitY;
    float z=q*q*blend.entryZ+2.0f*q*t*blend.controlZ+t*t*blend.exitZ;
    if (!validXYZ(x,y,z)) return false;
    float dx=x-lastX, dy=y-lastY, dz=z-lastZ;
    length+=sqrtf(dx*dx+dy*dy+dz*dz);
    lastX=x; lastY=y; lastZ=z;
  }
  blend.estimatedLength=length;
  blend.valid=true;
  return true;
}

void cornerBlendSample(const CornerBlend &blend, float t,
                       float &x, float &y, float &z) {
  if (t<0.0f) t=0.0f;
  if (t>1.0f) t=1.0f;
  float q=1.0f-t;
  x=q*q*blend.entryX+2.0f*q*t*blend.controlX+t*t*blend.exitX;
  y=q*q*blend.entryY+2.0f*q*t*blend.controlY+t*t*blend.exitY;
  z=q*q*blend.entryZ+2.0f*q*t*blend.controlZ+t*t*blend.exitZ;
}
