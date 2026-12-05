/*
  EAZY LIFE Delta Robot - MG996R feedback calibration capture wizard
  Arduino Nano ATmega328P

  READ-ONLY: this sketch never attaches or commands a servo.
  The servo must be positioned at a known angle by a separate, safe
  controller/calibration setup before issuing a capture command.

  Wiring:
    Axis A: wiper A0, reference A1
    Axis B: wiper A2, reference A3
    Axis C: wiper A4, reference A5

  Serial Monitor: 115200 baud, newline enabled.

  Commands:
    A MIN 10       capture axis A at known angle 10 degrees
    A MID 90       capture axis A at known angle 90 degrees
    A MAX 170      capture axis A at known angle 170 degrees
    B MIN 10       same for axis B
    C MAX 170      same for axis C
    SHOW           show captured points and validation
    CLEAR          clear all captures

  Replace example angles with the actual safe angles used for each axis.
  Never force a mechanical endpoint. Keep the mechanism unloaded/supported.
*/

#include <Arduino.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

const byte AXIS_COUNT = 3;
const byte WIPER_PIN[3] = {A0, A2, A4};
const byte REFERENCE_PIN[3] = {A1, A3, A5};
const char AXIS_NAME[3] = {'A', 'B', 'C'};

const byte CAPTURE_MIN = 0;
const byte CAPTURE_MID = 1;
const byte CAPTURE_MAX = 2;
const byte CAPTURE_SAMPLES = 32;
const unsigned long CAPTURE_SAMPLE_INTERVAL_MS = 3;
const int MIN_REFERENCE_RAW = 40;
const int MIN_WIPER_RAW = 2;
const int MAX_WIPER_RAW = 1021;
const float MIN_ENDPOINT_RATIO_SPAN = 0.05f;

struct CapturePoint {
  float ratio;
  float angle;
  bool valid;
};

CapturePoint captured[AXIS_COUNT][3];
char commandBuffer[40];
byte commandLength = 0;
bool captureActive = false;
byte captureAxis = 0;
byte capturePoint = 0;
float captureAngle = 0.0f;
byte sampleCount = 0;
float ratioTotal = 0.0f;
int latestWiper = 0;
int latestReference = 0;
unsigned long lastCaptureSampleMs = 0;

void clearCaptures() {
  for (byte axis = 0; axis < AXIS_COUNT; axis++) {
    for (byte point = 0; point < 3; point++) {
      captured[axis][point].ratio = 0.0f;
      captured[axis][point].angle = 0.0f;
      captured[axis][point].valid = false;
    }
  }
}

bool axisCalibrationValid(byte axis) {
  CapturePoint &low = captured[axis][CAPTURE_MIN];
  CapturePoint &mid = captured[axis][CAPTURE_MID];
  CapturePoint &high = captured[axis][CAPTURE_MAX];

  if (!low.valid || !high.valid) return false;
  if (high.angle <= low.angle) return false;
  if (fabsf(high.ratio - low.ratio) < MIN_ENDPOINT_RATIO_SPAN) return false;

  if (mid.valid) {
    float lowerRatio = low.ratio < high.ratio ? low.ratio : high.ratio;
    float upperRatio = low.ratio > high.ratio ? low.ratio : high.ratio;
    if (mid.angle <= low.angle || mid.angle >= high.angle) return false;
    if (mid.ratio <= lowerRatio || mid.ratio >= upperRatio) return false;
  }
  return true;
}

void showAxis(byte axis) {
  Serial.print(F("AXIS "));
  Serial.println(AXIS_NAME[axis]);

  const char *labels[3] = {"MIN", "MID", "MAX"};
  for (byte point = 0; point < 3; point++) {
    Serial.print(F("  "));
    Serial.print(labels[point]);
    Serial.print(F(": "));
    if (!captured[axis][point].valid) {
      Serial.println(F("not captured"));
    } else {
      Serial.print(captured[axis][point].angle, 1);
      Serial.print(F(" deg, ratio "));
      Serial.println(captured[axis][point].ratio, 5);
    }
  }

  if (axisCalibrationValid(axis)) {
    CapturePoint &low = captured[axis][CAPTURE_MIN];
    CapturePoint &high = captured[axis][CAPTURE_MAX];
    Serial.print(F("  VALID: feedbackConfigureAxis("));
    Serial.print(axis);
    Serial.print(F(", "));
    Serial.print(low.ratio, 5);
    Serial.print(F("f, "));
    Serial.print(high.ratio, 5);
    Serial.print(F("f, "));
    Serial.print(low.angle, 1);
    Serial.print(F("f, "));
    Serial.print(high.angle, 1);
    Serial.println(F("f);"));

    CapturePoint &mid = captured[axis][CAPTURE_MID];
    if (mid.valid) {
      Serial.print(F("  3-POINT: feedbackConfigureAxis3Point("));
      Serial.print(axis);
      Serial.print(F(", "));
      Serial.print(low.ratio, 5);
      Serial.print(F("f, "));
      Serial.print(mid.ratio, 5);
      Serial.print(F("f, "));
      Serial.print(high.ratio, 5);
      Serial.print(F("f, "));
      Serial.print(low.angle, 1);
      Serial.print(F("f, "));
      Serial.print(mid.angle, 1);
      Serial.print(F("f, "));
      Serial.print(high.angle, 1);
      Serial.println(F("f);"));

      float fraction = (mid.angle - low.angle) / (high.angle - low.angle);
      float expected = low.ratio + fraction * (high.ratio - low.ratio);
      float deviation = fabsf(mid.ratio - expected);
      Serial.print(F("  MID LINEARITY DEVIATION: "));
      Serial.print(deviation, 5);
      Serial.println(F(" ratio units; 3-point mapping uses the measured midpoint."));
    }
  } else {
    Serial.println(F("  INCOMPLETE/INVALID: check angles, endpoint span and monotonicity."));
  }
}

void showAll() {
  for (byte axis = 0; axis < AXIS_COUNT; axis++) showAxis(axis);
}

void startCapture(byte axis, byte point, float angle) {
  captureAxis = axis;
  capturePoint = point;
  captureAngle = angle;
  sampleCount = 0;
  ratioTotal = 0.0f;
  captureActive = true;
  lastCaptureSampleMs = millis();

  Serial.print(F("CAPTURING axis "));
  Serial.print(AXIS_NAME[axis]);
  Serial.print(F(" at "));
  Serial.print(angle, 1);
  Serial.println(F(" deg. Keep servo still..."));
}

void finishCapture() {
  float averageRatio = ratioTotal / (float)CAPTURE_SAMPLES;
  CapturePoint &point = captured[captureAxis][capturePoint];
  point.ratio = averageRatio;
  point.angle = captureAngle;
  point.valid = true;
  captureActive = false;

  Serial.print(F("CAPTURED "));
  Serial.print(AXIS_NAME[captureAxis]);
  Serial.print(F(" ratio="));
  Serial.println(averageRatio, 5);
  showAxis(captureAxis);
}

void processCommand(char *line) {
  while (*line == ' ' || *line == '\t') line++;
  if (strcmp(line, "SHOW") == 0 || strcmp(line, "show") == 0) {
    showAll();
    return;
  }
  if (strcmp(line, "CLEAR") == 0 || strcmp(line, "clear") == 0) {
    clearCaptures();
    Serial.println(F("All captures cleared."));
    return;
  }

  char axisChar = 0;
  char pointName[8] = {0};
  float angle = 0.0f;
  char extra = 0;
  int fields = sscanf(line, " %c %7s %f %c", &axisChar, pointName, &angle, &extra);

  if (fields != 3 || angle < 0.0f || angle > 180.0f) {
    Serial.println(F("Use: A MIN 10 | A MID 90 | A MAX 170 | SHOW | CLEAR"));
    return;
  }

  byte axis;
  if (axisChar == 'A' || axisChar == 'a') axis = 0;
  else if (axisChar == 'B' || axisChar == 'b') axis = 1;
  else if (axisChar == 'C' || axisChar == 'c') axis = 2;
  else {
    Serial.println(F("Unknown axis. Use A, B or C."));
    return;
  }

  byte point;
  if (strcmp(pointName, "MIN") == 0 || strcmp(pointName, "min") == 0) point = CAPTURE_MIN;
  else if (strcmp(pointName, "MID") == 0 || strcmp(pointName, "mid") == 0) point = CAPTURE_MID;
  else if (strcmp(pointName, "MAX") == 0 || strcmp(pointName, "max") == 0) point = CAPTURE_MAX;
  else {
    Serial.println(F("Point must be MIN, MID or MAX."));
    return;
  }

  startCapture(axis, point, angle);
}

void readSerialCommands() {
  while (Serial.available() > 0 && !captureActive) {
    char ch = Serial.read();
    if (ch == '\r') continue;
    if (ch == '\n') {
      commandBuffer[commandLength] = '\0';
      if (commandLength > 0) processCommand(commandBuffer);
      commandLength = 0;
    } else if (commandLength < sizeof(commandBuffer) - 1) {
      commandBuffer[commandLength++] = ch;
    } else {
      commandLength = 0;
      Serial.println(F("Command too long. Try again."));
    }
  }
}

void updateCapture(unsigned long nowMs) {
  if (!captureActive || nowMs - lastCaptureSampleMs < CAPTURE_SAMPLE_INTERVAL_MS) return;
  lastCaptureSampleMs = nowMs;

  int wiper = analogRead(WIPER_PIN[captureAxis]);
  int reference = analogRead(REFERENCE_PIN[captureAxis]);
  latestWiper = wiper;
  latestReference = reference;

  if (reference < MIN_REFERENCE_RAW ||
      wiper < MIN_WIPER_RAW || wiper > MAX_WIPER_RAW) {
    captureActive = false;
    Serial.println(F("CAPTURE FAILED: invalid ADC reading. Check reference, wiper and wiring."));
    return;
  }

  float ratio = (float)wiper / (float)reference;
  if (ratio < 0.01f || ratio > 0.99f) {
    captureActive = false;
    Serial.println(F("CAPTURE FAILED: ratio outside expected potentiometer range."));
    return;
  }

  ratioTotal += ratio;
  sampleCount++;
  if (sampleCount >= CAPTURE_SAMPLES) finishCapture();
}

void setup() {
  Serial.begin(115200);
  analogReference(DEFAULT);
  clearCaptures();

  Serial.println(F("\nEAZY LIFE - Delta MG996R feedback calibration capture"));
  Serial.println(F("READ-ONLY: no servo signal pins are attached or driven."));
  Serial.println(F("Move/command the selected servo to a known angle using a separate safe controller."));
  Serial.println(F("Then enter: A MIN 10, A MID 90, A MAX 170 (use your actual safe angles)."));
  Serial.println(F("Capture each point only after the servo has stopped moving."));
  Serial.println(F("Commands: SHOW, CLEAR. LCD must remain disconnected from A4/A5."));
  Serial.println();
}

void loop() {
  readSerialCommands();
  updateCapture(millis());
}
