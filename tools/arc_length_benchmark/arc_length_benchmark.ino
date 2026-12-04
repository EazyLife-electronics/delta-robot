// Standalone ATmega328P timing/RAM diagnostic for the adaptive arc lookup.
// No servo outputs are attached or commanded by this sketch.
#include "../../openloop/path_sampler.h"

extern char *__brkval;
extern char __heap_start;

volatile float benchmarkSink = 0.0f;

int benchmarkFreeRam() {
  char stackTop;
  char *heapEnd = __brkval ? __brkval : &__heap_start;
  return (int)(&stackTop - heapEnd);
}

void setup() {
  Serial.begin(115200);
  while (!Serial) { }

  CartesianPathSegment curve;
  pathSegmentSetQuadratic(curve,
    0.0f, 0.0f, 0.0f,
    50.0f, 0.0f, 0.0f,
    50.0f, 50.0f, 0.0f);

  PathArcLookup lookup;
  unsigned long buildStart = micros();
  bool accepted = pathArcLookupBuild(curve, lookup, 0.1f, 0.1f);
  unsigned long buildTime = micros() - buildStart;

  Serial.println(F("Adaptive arc lookup Nano benchmark"));
  Serial.print(F("sizeof(PathArcLookup): "));
  Serial.print(sizeof(PathArcLookup));
  Serial.println(F(" bytes"));
  Serial.print(F("build accepted: "));
  Serial.println(accepted ? F("YES") : F("NO"));
  Serial.print(F("build time: "));
  Serial.print(buildTime);
  Serial.println(F(" us"));

  if (!accepted) {
    Serial.println(F("Curve rejected; no sampling benchmark."));
    Serial.print(F("free SRAM estimate: "));
    Serial.println(benchmarkFreeRam());
    return;
  }

  Serial.print(F("lookup nodes: "));
  Serial.println(lookup.count);

  const unsigned int iterations = 2000;
  unsigned long totalSampleTime = 0;
  unsigned long maxSampleTime = 0;
  float x = 0.0f, y = 0.0f, z = 0.0f;

  for (unsigned int i=0; i<iterations; ++i) {
    float fraction = (float)(i % 1000) / 999.0f;
    float distance = fraction * lookup.distance[lookup.count-1];
    unsigned long sampleStart = micros();
    pathArcLookupSample(curve, lookup, distance, x, y, z);
    unsigned long elapsed = micros() - sampleStart;
    totalSampleTime += elapsed;
    if (elapsed > maxSampleTime) maxSampleTime = elapsed;
    benchmarkSink = x + y + z;
  }

  Serial.print(F("sample iterations: "));
  Serial.println(iterations);
  Serial.print(F("sample total: "));
  Serial.print(totalSampleTime);
  Serial.println(F(" us"));
  Serial.print(F("sample average: "));
  Serial.print((float)totalSampleTime / iterations, 2);
  Serial.println(F(" us (micros resolution applies)"));
  Serial.print(F("sample max observed: "));
  Serial.print(maxSampleTime);
  Serial.println(F(" us (micros resolution applies)"));
  Serial.print(F("free SRAM estimate after benchmark: "));
  Serial.println(benchmarkFreeRam());
}

void loop() {
}
