#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include "../../openloop/path_sampler.h"

struct TestPoint { double x, y, z; };
struct TestCurve {
  const char *name;
  TestPoint p0, control, p1;
};

static TestPoint pointAt(const TestCurve &c, double t) {
  double q = 1.0 - t;
  return {
    q*q*c.p0.x + 2.0*q*t*c.control.x + t*t*c.p1.x,
    q*q*c.p0.y + 2.0*q*t*c.control.y + t*t*c.p1.y,
    q*q*c.p0.z + 2.0*q*t*c.control.z + t*t*c.p1.z
  };
}

static double speedAt(const TestCurve &c, double t) {
  double q = 1.0 - t;
  double dx = 2.0*(q*(c.control.x-c.p0.x)+t*(c.p1.x-c.control.x));
  double dy = 2.0*(q*(c.control.y-c.p0.y)+t*(c.p1.y-c.control.y));
  double dz = 2.0*(q*(c.control.z-c.p0.z)+t*(c.p1.z-c.control.z));
  return std::sqrt(dx*dx + dy*dy + dz*dz);
}

// High-resolution double-precision Simpson reference, used only by this host test.
static double referenceLength(const TestCurve &c, double endT) {
  const int steps = 1000;
  double h = endT / steps;
  double sum = speedAt(c, 0.0) + speedAt(c, endT);
  for (int i=1; i<steps; ++i)
    sum += (i & 1 ? 4.0 : 2.0) * speedAt(c, h*i);
  return sum*h/3.0;
}

static double referenceParameter(const TestCurve &c, double fraction, double total) {
  double target = fraction*total, low = 0.0, high = 1.0;
  for (int i=0; i<42; ++i) {
    double mid = (low+high)*0.5;
    if (referenceLength(c, mid) < target) low = mid;
    else high = mid;
  }
  return (low+high)*0.5;
}

static double pointError(const TestPoint &a, const TestPoint &b) {
  double dx=a.x-b.x, dy=a.y-b.y, dz=a.z-b.z;
  return std::sqrt(dx*dx+dy*dy+dz*dz);
}

static CartesianPathSegment makeSegment(const TestCurve &c) {
  CartesianPathSegment s;
  pathSegmentSetQuadratic(s,
    (float)c.p0.x,(float)c.p0.y,(float)c.p0.z,
    (float)c.control.x,(float)c.control.y,(float)c.control.z,
    (float)c.p1.x,(float)c.p1.y,(float)c.p1.z);
  return s;
}

static double adaptivePositionError(const TestCurve &c,
                                    const CartesianPathSegment &segment,
                                    const PathArcLookup &lookup,
                                    double total) {
  double maxError=0.0;
  float x,y,z;
  for (int i=1; i<200; ++i) {
    double fraction=i/200.0;
    float distance=(float)(fraction*lookup.distance[lookup.count-1]);
    pathArcLookupSample(segment,lookup,distance,x,y,z);
    TestPoint expected=pointAt(c,referenceParameter(c,fraction,total));
    TestPoint actual={(double)x,(double)y,(double)z};
    maxError=std::max(maxError,pointError(actual,expected)/total);
  }
  return maxError;
}

static double uniform16PositionError(const TestCurve &c,
                                     const CartesianPathSegment &segment,
                                     double total) {
  double cumulative[17]={0.0};
  TestPoint previous=pointAt(c,0.0);
  for (int i=1; i<=16; ++i) {
    TestPoint next=pointAt(c,i/16.0);
    cumulative[i]=cumulative[i-1]+pointError(previous,next);
    previous=next;
  }
  double maxError=0.0;
  for (int i=1; i<200; ++i) {
    double fraction=i/200.0;
    double distance=fraction*cumulative[16];
    int index=1;
    while (index<16 && cumulative[index]<distance) ++index;
    double span=cumulative[index]-cumulative[index-1];
    double part=span>0.0 ? (distance-cumulative[index-1])/span : 0.0;
    double t=((index-1)+part)/16.0;
    TestPoint actual=pointAt(c,t);
    TestPoint expected=pointAt(c,referenceParameter(c,fraction,total));
    maxError=std::max(maxError,pointError(actual,expected)/total);
  }
  (void)segment;
  return maxError;
}

int main() {
  const TestCurve curves[] = {
    {"symmetric-90deg", {0,0,0}, {50,0,0}, {50,50,0}},
    {"shallow", {0,0,0}, {50,10,0}, {100,0,0}},
    {"tight-u-like", {0,0,0}, {50,100,0}, {0,100,0}},
    {"asymmetric-high-curvature", {0,0,0}, {10,100,0}, {100,20,0}},
    {"near-stationary-parameter", {0,0,0}, {100,0,0}, {1,0.1,0}},
    {"three-dimensional", {0,0,0}, {40,35,30}, {80,0,60}},
    {"straight-nonuniform-parameter", {0,0,0}, {10,0,0}, {100,0,0}}
  };

  bool failed=false;
  std::printf("sizeof(PathArcLookup)=%u bytes; max_nodes=%u\n",
              (unsigned)sizeof(PathArcLookup), PATH_ARC_LOOKUP_MAX_NODES);

  for (const TestCurve &curve : curves) {
    CartesianPathSegment segment=makeSegment(curve);
    PathArcLookup lookup;
    double exactLength=referenceLength(curve,1.0);
    double uniformError=uniform16PositionError(curve,segment,exactLength);
    bool accepted=pathArcLookupBuild(segment,lookup,0.1f,0.1f);

    if (!accepted) {
      std::printf("%s: adaptive REJECT (17-node cap or validation); uniform16 max_position_error=%.6f%%\n",
                  curve.name,uniformError*100.0);
      continue;
    }

    if (lookup.count<2 || lookup.count>PATH_ARC_LOOKUP_MAX_NODES) {
      std::fprintf(stderr,"%s: invalid node count %u\n",curve.name,lookup.count);
      failed=true;
      continue;
    }

    double tableLength=lookup.distance[lookup.count-1];
    double lengthError=std::fabs(tableLength-exactLength)/exactLength;
    double adaptiveError=adaptivePositionError(curve,segment,lookup,exactLength);
    std::printf("%s: adaptive ACCEPT nodes=%u length_error=%.6f%% adaptive_position_error=%.6f%% uniform16_position_error=%.6f%%\n",
                curve.name,lookup.count,lengthError*100.0,
                adaptiveError*100.0,uniformError*100.0);
    if (!std::isfinite(lengthError) || !std::isfinite(adaptiveError) ||
        !std::isfinite(uniformError)) {
      failed=true;
    }
    // Accepted curves must stay below 0.1% normalized position error.
    // Curves that cannot meet this bound within 17 nodes must be rejected.
    if (adaptiveError > 0.001) {
      std::fprintf(stderr,"%s: accepted lookup exceeded 0.1%% position-error limit\\n",
                   curve.name);
      failed=true;
    }
  }

  CartesianPathSegment validSegment=makeSegment(curves[0]);
  PathArcLookup lookup;
  if (pathArcLookupBuild(validSegment,lookup,0.0f,0.1f)) {
    std::fprintf(stderr,"zero tolerance was incorrectly accepted\n");
    failed=true;
  }
  validSegment.x0=std::numeric_limits<float>::quiet_NaN();
  if (pathArcLookupBuild(validSegment,lookup,0.1f,0.1f)) {
    std::fprintf(stderr,"NaN geometry was incorrectly accepted\n");
    failed=true;
  }

  return failed ? 1 : 0;
}
