#pragma once
// Bounded adaptive arc-length lookup for one active quadratic Bezier.
// Include after path_sampler.h so CartesianPathSegment and its helpers exist.
// No heap allocation, recursion, delay(), or blocking waits.

#define PATH_ARC_LOOKUP_MAX_NODES 17
#define PATH_ARC_LOOKUP_MAX_STACK 16

struct PathArcLookup {
  float t[PATH_ARC_LOOKUP_MAX_NODES];
  float distance[PATH_ARC_LOOKUP_MAX_NODES];
  byte count;
  bool valid;
};

void pathArcLookupClear(PathArcLookup &lookup) {
  lookup.count = 0;
  lookup.valid = false;
}

// Builds a piecewise chord-length table using bounded depth-first subdivision.
// A leaf is accepted only when both its chord excess and midpoint distance
// imbalance are within caller-supplied tolerances. These are numerical
// approximation controls, not motion-safety limits.
bool pathArcLookupBuild(const CartesianPathSegment &segment,
                        PathArcLookup &lookup,
                        float flatnessTolerance,
                        float balanceTolerance) {
  pathArcLookupClear(lookup);

  if (segment.type != PATH_SEGMENT_QUADRATIC ||
      flatnessTolerance <= 0.0f || balanceTolerance <= 0.0f) {
    return false;
  }

  float stackT0[PATH_ARC_LOOKUP_MAX_STACK];
  float stackT1[PATH_ARC_LOOKUP_MAX_STACK];
  byte stackCount = 1;

  stackT0[0] = 0.0f;
  stackT1[0] = 1.0f;

  lookup.t[0] = 0.0f;
  lookup.distance[0] = 0.0f;
  lookup.count = 1;

  while (stackCount > 0) {
    stackCount--;
    float t0 = stackT0[stackCount];
    float t1 = stackT1[stackCount];
    float tm = (t0 + t1) * 0.5f;

    float x0,y0,z0, xm,ym,zm, x1,y1,z1;
    pathQuadraticPoint(segment,t0,x0,y0,z0);
    pathQuadraticPoint(segment,tm,xm,ym,zm);
    pathQuadraticPoint(segment,t1,x1,y1,z1);

    float left = pathPointDistance(x0,y0,z0,xm,ym,zm);
    float right = pathPointDistance(xm,ym,zm,x1,y1,z1);
    float chord = pathPointDistance(x0,y0,z0,x1,y1,z1);
    float excess = left + right - chord;
    float balance = fabsf(left - right);

    if (excess <= flatnessTolerance &&
        balance <= balanceTolerance) {
      if (lookup.count >= PATH_ARC_LOOKUP_MAX_NODES) {
        pathArcLookupClear(lookup);
        return false;
      }

      byte last = lookup.count - 1;
      float px,py,pz;
      pathQuadraticPoint(segment,lookup.t[last],px,py,pz);
      float step = pathPointDistance(px,py,pz,x1,y1,z1);
      if (step <= 0.000001f) {
        pathArcLookupClear(lookup);
        return false;
      }

      lookup.t[lookup.count] = t1;
      lookup.distance[lookup.count] =
        lookup.distance[last] + step;
      lookup.count++;
    } else {
      // Push right first so the left interval is processed first.
      if (stackCount + 2 > PATH_ARC_LOOKUP_MAX_STACK) {
        pathArcLookupClear(lookup);
        return false;
      }
      stackT0[stackCount] = tm;
      stackT1[stackCount] = t1;
      stackCount++;
      stackT0[stackCount] = t0;
      stackT1[stackCount] = tm;
      stackCount++;
    }
  }

  if (lookup.count < 2 ||
      lookup.t[lookup.count - 1] < 0.999999f ||
      lookup.distance[lookup.count - 1] <= 0.0001f) {
    pathArcLookupClear(lookup);
    return false;
  }

  lookup.valid = true;
  return true;
}

// Returns true only at the curve endpoint. Interior samples use a bounded
// linear table search, interpolate t by cumulative distance, then evaluate
// the quadratic once.
bool pathArcLookupSample(const CartesianPathSegment &segment,
                         const PathArcLookup &lookup,
                         float distance,
                         float &x, float &y, float &z) {
  if (!lookup.valid || lookup.count < 2) return false;

  byte last = lookup.count - 1;
  if (distance <= 0.0f) {
    pathQuadraticPoint(segment,0.0f,x,y,z);
    return false;
  }
  if (distance >= lookup.distance[last]) {
    pathQuadraticPoint(segment,1.0f,x,y,z);
    return true;
  }

  for (byte i=1; i<lookup.count; i++) {
    if (distance <= lookup.distance[i]) {
      float d0 = lookup.distance[i-1];
      float d1 = lookup.distance[i];
      float span = d1 - d0;
      if (span <= 0.000001f) return false;
      float fraction = (distance - d0) / span;
      float t = lookup.t[i-1] +
        (lookup.t[i] - lookup.t[i-1]) * fraction;
      pathQuadraticPoint(segment,t,x,y,z);
      return false;
    }
  }

  pathQuadraticPoint(segment,1.0f,x,y,z);
  return true;
}
