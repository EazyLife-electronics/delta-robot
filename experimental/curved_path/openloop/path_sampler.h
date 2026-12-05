#pragma once
// Compact composite Cartesian path sampler.
// Segment types: 0 = line, 1 = quadratic Bezier. No dynamic allocation.
#include <Arduino.h>
#include <math.h>

#define PATH_SEGMENT_LINE 0
#define PATH_SEGMENT_QUADRATIC 1
#define PATH_CURVE_ARC_STEPS 16

struct CartesianPathSegment {
  byte type;
  float x0, y0, z0;
  float cx, cy, cz;
  float x1, y1, z1;
  float length;
};

void pathLinePoint(const CartesianPathSegment &segment, float t,
                   float &x, float &y, float &z) {
  if (t < 0.0f) t = 0.0f;
  if (t > 1.0f) t = 1.0f;
  x = segment.x0 + (segment.x1 - segment.x0) * t;
  y = segment.y0 + (segment.y1 - segment.y0) * t;
  z = segment.z0 + (segment.z1 - segment.z0) * t;
}

void pathQuadraticPoint(const CartesianPathSegment &segment, float t,
                        float &x, float &y, float &z) {
  if (t < 0.0f) t = 0.0f;
  if (t > 1.0f) t = 1.0f;
  float q = 1.0f - t;
  x = q*q*segment.x0 + 2.0f*q*t*segment.cx + t*t*segment.x1;
  y = q*q*segment.y0 + 2.0f*q*t*segment.cy + t*t*segment.y1;
  z = q*q*segment.z0 + 2.0f*q*t*segment.cz + t*t*segment.z1;
}

float pathPointDistance(float ax, float ay, float az,
                        float bx, float by, float bz) {
  float dx=bx-ax, dy=by-ay, dz=bz-az;
  return sqrtf(dx*dx + dy*dy + dz*dz);
}

void pathSegmentSetLine(CartesianPathSegment &segment,
                        float x0, float y0, float z0,
                        float x1, float y1, float z1) {
  segment.type = PATH_SEGMENT_LINE;
  segment.x0=x0; segment.y0=y0; segment.z0=z0;
  segment.cx=x0; segment.cy=y0; segment.cz=z0;
  segment.x1=x1; segment.y1=y1; segment.z1=z1;
  segment.length=pathPointDistance(x0,y0,z0,x1,y1,z1);
}

void pathSegmentSetQuadratic(CartesianPathSegment &segment,
                             float x0, float y0, float z0,
                             float cx, float cy, float cz,
                             float x1, float y1, float z1) {
  segment.type = PATH_SEGMENT_QUADRATIC;
  segment.x0=x0; segment.y0=y0; segment.z0=z0;
  segment.cx=cx; segment.cy=cy; segment.cz=cz;
  segment.x1=x1; segment.y1=y1; segment.z1=z1;

  float lastX=x0, lastY=y0, lastZ=z0;
  float length=0.0f;
  for (byte i=1; i<=PATH_CURVE_ARC_STEPS; i++) {
    float t=(float)i/(float)PATH_CURVE_ARC_STEPS;
    float x,y,z;
    pathQuadraticPoint(segment,t,x,y,z);
    length += pathPointDistance(lastX,lastY,lastZ,x,y,z);
    lastX=x; lastY=y; lastZ=z;
  }
  segment.length=length;
}

float compositePathLength(const CartesianPathSegment *segments, byte count) {
  float total=0.0f;
  for (byte i=0; i<count; i++) total += segments[i].length;
  return total;
}

// Checks ordered segment geometry and continuity. This does not perform
// workspace/IK validation; the playback preflight and runtime guards must do so.
bool compositePathValidate(const CartesianPathSegment *segments, byte count,
                           float joinTolerance) {
  if (count == 0 || joinTolerance < 0.0f) return false;
  for (byte i=0; i<count; i++) {
    if (segments[i].type != PATH_SEGMENT_LINE &&
        segments[i].type != PATH_SEGMENT_QUADRATIC) return false;
    if (segments[i].length <= 0.01f) return false;
    if (i > 0) {
      float gap=pathPointDistance(segments[i-1].x1,segments[i-1].y1,
                                  segments[i-1].z1,segments[i].x0,
                                  segments[i].y0,segments[i].z0);
      if (gap > joinTolerance) return false;
    }
  }
  return true;
}

// Maps distance along one segment to XYZ. Quadratic Beziers use a bounded
// 16-chord arc-length approximation; Bezier t is never treated as distance.
bool pathSegmentSample(const CartesianPathSegment &segment, float distance,
                       float &x, float &y, float &z) {
  if (segment.length <= 0.0001f) {
    x=segment.x1; y=segment.y1; z=segment.z1;
    return false;
  }
  if (distance <= 0.0f) {
    x=segment.x0; y=segment.y0; z=segment.z0;
    return false;
  }
  if (distance >= segment.length) {
    x=segment.x1; y=segment.y1; z=segment.z1;
    return true;
  }

  if (segment.type == PATH_SEGMENT_LINE) {
    float t=distance/segment.length;
    pathLinePoint(segment,t,x,y,z);
    return false;
  }

  float accumulated=0.0f;
  float lastX=segment.x0, lastY=segment.y0, lastZ=segment.z0;
  for (byte i=1; i<=PATH_CURVE_ARC_STEPS; i++) {
    float t1=(float)i/(float)PATH_CURVE_ARC_STEPS;
    float nextX,nextY,nextZ;
    pathQuadraticPoint(segment,t1,nextX,nextY,nextZ);
    float chord=pathPointDistance(lastX,lastY,lastZ,nextX,nextY,nextZ);
    if (accumulated+chord >= distance) {
      float fraction=(chord > 0.000001f)
        ? (distance-accumulated)/chord : 0.0f;
      float t0=(float)(i-1)/(float)PATH_CURVE_ARC_STEPS;
      float t=t0+(t1-t0)*fraction;
      pathQuadraticPoint(segment,t,x,y,z);
      return false;
    }
    accumulated += chord;
    lastX=nextX; lastY=nextY; lastZ=nextZ;
  }

  x=segment.x1; y=segment.y1; z=segment.z1;
  return true;
}

// Maps one scalar distance across a caller-owned ordered segment array.
// Returns true only when the path endpoint has been reached.
bool compositePathSample(const CartesianPathSegment *segments, byte count,
                         float distance, float &x, float &y, float &z) {
  if (count == 0) return false;
  float total=compositePathLength(segments,count);
  if (distance <= 0.0f) {
    x=segments[0].x0; y=segments[0].y0; z=segments[0].z0;
    return false;
  }
  if (distance >= total) {
    x=segments[count-1].x1;
    y=segments[count-1].y1;
    z=segments[count-1].z1;
    return true;
  }

  float remaining=distance;
  for (byte i=0; i<count; i++) {
    if (remaining <= segments[i].length || i == count-1) {
      // Reaching an internal segment boundary is not the end of the composite path.
      pathSegmentSample(segments[i],remaining,x,y,z);
      return false;
    }
    remaining -= segments[i].length;
  }
  return true;
}


// Adaptive lookup is isolated and not yet connected to playback sampling.
#include "arc_length_lookup.h"
