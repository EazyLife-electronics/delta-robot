#pragma once
// Bounded adaptive arc-length lookup for one active quadratic Bezier.
// Include after path_sampler.h so CartesianPathSegment and its helpers exist.
// No heap allocation, recursion, delay(), or blocking waits.

#define PATH_ARC_LOOKUP_MAX_NODES 17

struct PathArcLookup {
  float t[PATH_ARC_LOOKUP_MAX_NODES];
  float distance[PATH_ARC_LOOKUP_MAX_NODES];
  byte count;
  bool valid;
};


bool pathArcLookupFinite(float value) {
  return value == value && fabsf(value) <= 1.0e20f;
}

void pathArcLookupClear(PathArcLookup &lookup) {
  lookup.count = 0;
  lookup.valid = false;
}

// Builds a piecewise chord-length table using bounded iterative refinement.
// A leaf is accepted only when both its chord excess and midpoint distance
// imbalance are within caller-supplied tolerances. These are numerical
// approximation controls, not motion-safety limits.
bool pathArcLookupBuild(const CartesianPathSegment &segment,
                        PathArcLookup &lookup,
                        float flatnessTolerance,
                        float balanceTolerance) {
  pathArcLookupClear(lookup);

  if (segment.type != PATH_SEGMENT_QUADRATIC ||
      flatnessTolerance <= 0.0f || balanceTolerance <= 0.0f ||
      !(flatnessTolerance == flatnessTolerance) ||
      !(balanceTolerance == balanceTolerance) ||
      fabsf(flatnessTolerance) > 1.0e20f ||
      fabsf(balanceTolerance) > 1.0e20f ||
      !pathArcLookupFinite(segment.x0) ||
      !pathArcLookupFinite(segment.y0) ||
      !pathArcLookupFinite(segment.z0) ||
      !pathArcLookupFinite(segment.cx) ||
      !pathArcLookupFinite(segment.cy) ||
      !pathArcLookupFinite(segment.cz) ||
      !pathArcLookupFinite(segment.x1) ||
      !pathArcLookupFinite(segment.y1) ||
      !pathArcLookupFinite(segment.z1)) {
    return false;
  }

  // Reuse the final table arrays as the subdivision workspace. This avoids
  // the 128-byte pair of temporary float stacks that a depth-first approach
  // would require on the ATmega328P.
  lookup.t[0] = 0.0f;
  lookup.t[1] = 1.0f;
  lookup.count = 2;

  bool splitNeeded = true;
  while (splitNeeded) {
    splitNeeded = false;

    for (byte i=0; i<lookup.count-1; i++) {
      float t0=lookup.t[i];
      float t1=lookup.t[i+1];
      float tm=(t0+t1)*0.5f;

      float x0,y0,z0, xq1,yq1,zq1, xm,ym,zm, xq3,yq3,zq3, x1,y1,z1;
      float tq1=t0+(t1-t0)*0.25f;
      float tq3=t0+(t1-t0)*0.75f;
      pathQuadraticPoint(segment,t0,x0,y0,z0);
      pathQuadraticPoint(segment,tq1,xq1,yq1,zq1);
      pathQuadraticPoint(segment,tm,xm,ym,zm);
      pathQuadraticPoint(segment,tq3,xq3,yq3,zq3);
      pathQuadraticPoint(segment,t1,x1,y1,z1);

      float d0=pathPointDistance(x0,y0,z0,xq1,yq1,zq1);
      float d1=pathPointDistance(xq1,yq1,zq1,xm,ym,zm);
      float d2=pathPointDistance(xm,ym,zm,xq3,yq3,zq3);
      float d3=pathPointDistance(xq3,yq3,zq3,x1,y1,z1);
      float left=pathPointDistance(x0,y0,z0,xm,ym,zm);
      float right=pathPointDistance(xm,ym,zm,x1,y1,z1);
      float chord=pathPointDistance(x0,y0,z0,x1,y1,z1);
      float excess=left+right-chord;
      float balance=fabsf(left-right);
      float sampledLength=d0+d1+d2+d3;
      // Detect non-uniform distance progression inside an interval. A
      // midpoint-only test misses symmetric speed variation whose two halves
      // happen to have equal lengths. Quarter samples expose that case.
      float quarterError=fabsf(d0-0.25f*sampledLength);
      float threeQuarterError=fabsf(d0+d1+d2-0.75f*sampledLength);
      float mappingError=quarterError>threeQuarterError ?
                         quarterError : threeQuarterError;
      if (!pathArcLookupFinite(d0) || !pathArcLookupFinite(d1) ||
          !pathArcLookupFinite(d2) || !pathArcLookupFinite(d3) ||
          !pathArcLookupFinite(left) || !pathArcLookupFinite(right) ||
          !pathArcLookupFinite(chord) || !pathArcLookupFinite(excess) ||
          !pathArcLookupFinite(balance) || !pathArcLookupFinite(sampledLength) ||
          !pathArcLookupFinite(mappingError)) {
        pathArcLookupClear(lookup);
        return false;
      }

      if (excess > flatnessTolerance ||
          balance > balanceTolerance ||
          mappingError > balanceTolerance) {
        if (lookup.count >= PATH_ARC_LOOKUP_MAX_NODES) {
          pathArcLookupClear(lookup);
          return false;
        }

        // Insert the midpoint in sorted parameter order.
        for (byte j=lookup.count; j>i+1; j--) {
          lookup.t[j]=lookup.t[j-1];
        }
        lookup.t[i+1]=tm;
        lookup.count++;
        splitNeeded=true;
        break; // Restart from the first interval after insertion.
      }
    }
  }

  // Build cumulative chord distances only after the final node set is known.
  lookup.distance[0]=0.0f;
  for (byte i=1; i<lookup.count; i++) {
    float x0,y0,z0, x1,y1,z1;
    pathQuadraticPoint(segment,lookup.t[i-1],x0,y0,z0);
    pathQuadraticPoint(segment,lookup.t[i],x1,y1,z1);
    float step=pathPointDistance(x0,y0,z0,x1,y1,z1);
    if (step <= 0.000001f) {
      pathArcLookupClear(lookup);
      return false;
    }
    lookup.distance[i]=lookup.distance[i-1]+step;
    if (!pathArcLookupFinite(lookup.distance[i])) {
      pathArcLookupClear(lookup);
      return false;
    }
  }

  if (lookup.count < 2 ||
      lookup.t[lookup.count-1] < 0.999999f ||
      lookup.distance[lookup.count-1] <= 0.0001f) {
    pathArcLookupClear(lookup);
    return false;
  }

  lookup.valid=true;
  return true;
}

// Returns true only at the curve endpoint. Interior samples use a bounded
// linear table search, interpolate t by cumulative distance, then evaluate
// the quadratic once.
bool pathArcLookupSample(const CartesianPathSegment &segment,
                         const PathArcLookup &lookup,
                         float distance,
                         float &x, float &y, float &z) {
  if (!lookup.valid || lookup.count < 2 ||
      !(distance == distance) || fabsf(distance) > 1.0e20f) {
    pathQuadraticPoint(segment,0.0f,x,y,z);
    return false;
  }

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
      if (span <= 0.000001f) {
        pathQuadraticPoint(segment,0.0f,x,y,z);
        return false;
      }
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
