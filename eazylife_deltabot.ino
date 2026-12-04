/*
  EAZY LIFE - 5-servo Delta Pick-and-Place Robot
  Arduino Nano ATmega328P

  3×3 Keypad + FN modifier layer
  Continuous gripper (smart recording)
  Single LED on FN key (pin 13)

  PIN ASSIGNMENT:
  Servos  : A=D3, B=D5, C=D6, Gripper=D9, Wrist=D10
  Keypad  : Rows = D2, D4, D7
            Cols = D8, D11, D12
  FN LED  : D13
  LCD I2C : A4 (SDA), A5 (SCL)
*/

#include <Servo.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Keypad.h>
#include <math.h>

LiquidCrystal_I2C lcd(0x27, 16, 4);

// -------------------- Pins --------------------
const byte SERVO_A_PIN   = 3;
const byte SERVO_B_PIN   = 5;
const byte SERVO_C_PIN   = 6;
const byte GRIPPER_PIN   = 9;
const byte WRIST_PIN     = 10;
const byte FN_LED_PIN    = 13;          // FN indicator LED

// 3×3 Keypad
const byte ROWS = 3;
const byte COLS = 3;
char keymap[ROWS][COLS] = {
  {'X', 'Y', 'Z'},   // X+  Y+  Z+
  {'x', 'y', 'z'},   // X-  Y-  Z-
  {'F', 'P', 'S'}    // FN  Play Stop
};
byte rowPins[ROWS] = {2, 4, 7};
byte colPins[COLS] = {8, 11, 12};
Keypad keypad = Keypad(makeKeymap(keymap), rowPins, colPins, ROWS, COLS);

Servo servoA, servoB, servoC, servoGripper, servoWrist;

// -------------------- Geometry (calibrate!) --------------------
// Matches delta_config.py: Python stores base/platform radii; this IK uses
// the corresponding equilateral-triangle side lengths for BASE_F/PLATFORM_E.
const float BASE_RADIUS     = 60.0f;
const float PLATFORM_RADIUS = 45.0f;
const float BASE_F     = BASE_RADIUS * 1.73205080757f;
const float PLATFORM_E = PLATFORM_RADIUS * 1.73205080757f;
const float UPPER_RF   = 150.0f;
const float LOWER_RE   = 260.0f;
const float X_MIN = -200, X_MAX = 200;
const float Y_MIN = -200, Y_MAX = 200;
const float Z_MIN = -240, Z_MAX = -20;

const float SERVO_A_OFFSET = 90, SERVO_B_OFFSET = 90, SERVO_C_OFFSET = 90;
const bool  SERVO_A_REVERSE = true, SERVO_B_REVERSE = true, SERVO_C_REVERSE = true;
const int   SERVO_MIN_ANGLE = 10, SERVO_MAX_ANGLE = 170;

// Continuous gripper range
const int GRIPPER_MIN_ANGLE   = 40;
const int GRIPPER_MAX_ANGLE   = 140;
const int GRIPPER_START_ANGLE = 90;

const int WRIST_MIN_ANGLE   = 0;
const int WRIST_MAX_ANGLE   = 180;
const int WRIST_START_ANGLE = 90;

// -------------------- State --------------------
float targetX = 0, targetY = 0, targetZ = -150;
int   gripperAngle = GRIPPER_START_ANGLE;
int   wristAngle   = WRIST_START_ANGLE;

const unsigned long DEBOUNCE_MS             = 35;
const unsigned long MANUAL_REPEAT_MS        = 120;
const unsigned long STEP_ADJUST_REPEAT_MS   = 300;
const unsigned long RECORD_IDLE_FINALIZE_MS = 5000;
const unsigned long WAYPOINT_SETTLE_MS      = 250;
const unsigned long GRIPPER_SETTLE_MS       = 400;
const unsigned long WRIST_SETTLE_MS         = 400;

const byte MAX_EVENTS     = 20;
const byte STEP_LEVEL_MIN = 0;
const byte STEP_LEVEL_MAX = 14;
byte stepLevel = 2;

// Event system
enum EventType : byte { EVENT_MOVE, EVENT_GRIP, EVENT_WRIST };
struct Event {
  int16_t x10, y10, z10;
  byte type;
  byte value;   // grip = angle, wrist = angle
};
Event events[MAX_EVENTS];
byte eventCount = 0, playbackIndex = 0;

bool recording = false, playing = false, paused = false, repeatMode = false;
bool memoryFull = false;
bool manualPositionChanged = false;
bool wristPositionChanged  = false;
bool gripperPositionChanged = false;
int  recordingStartWristAngle = WRIST_START_ANGLE;
int  recordingStartGripperAngle = GRIPPER_START_ANGLE;
bool playbackStartWristPending = false, playbackStartGripperPending = false;
unsigned long actionSettleDurationMs = WRIST_SETTLE_MS;
char pendingAxis = '?';
bool fnHeld = false;

// Playback motion
enum MotionMode : byte { MODE_IDLE, MODE_TRAVEL, MODE_ARRIVAL_SETTLE, MODE_ACTION_SETTLE };
MotionMode motionMode = MODE_IDLE;
float moveStartX, moveStartY, moveStartZ, moveEndX, moveEndY, moveEndZ;
float moveDistance = 0, moveProgress = 0;
unsigned long lastStepMs = 0, modeStartMs = 0;
unsigned long lastManualMs = 0, lastWristMs = 0, lastGripperMs = 0, lastLcdMs = 0;

unsigned long keyRepeatMs[9] = {0};

// -------------------- Math helpers --------------------
const float TAN30  = 0.57735026919f;
const float SIN120 = 0.86602540378f;
const float COS120 = -0.5f;
const float PI_F   = 3.14159265359f;
float radToDeg(float r) { return r * 180.0f / PI_F; }

// -------------------- Inverse Kinematics --------------------
bool deltaAngleYZ(float x0, float y0, float z0, float &theta) {
  if (fabs(z0) < 0.001f) return false;
  float y1 = -0.5f * TAN30 * BASE_F;
  y0 -= 0.5f * TAN30 * PLATFORM_E;
  float a = (x0*x0 + y0*y0 + z0*z0 + UPPER_RF*UPPER_RF - LOWER_RE*LOWER_RE - y1*y1) / (2.0f * z0);
  float b = (y1 - y0) / z0;
  float d = -(a + b*y1)*(a + b*y1) + UPPER_RF*(b*b*UPPER_RF + UPPER_RF);
  if (d < 0) return false;
  float yj = (y1 - a*b - sqrt(d)) / (b*b + 1.0f);
  float zj = a + b*yj;
  theta = atan2(-zj, y1 - yj);
  return isfinite(theta);
}

bool deltaIK(float x, float y, float z, float &a, float &b, float &c) {
  float ta, tb, tc;
  if (!deltaAngleYZ(x, y, z, ta)) return false;
  if (!deltaAngleYZ(x*COS120 + y*SIN120, y*COS120 - x*SIN120, z, tb)) return false;
  if (!deltaAngleYZ(x*COS120 - y*SIN120, y*COS120 + x*SIN120, z, tc)) return false;
  a = radToDeg(ta); b = radToDeg(tb); c = radToDeg(tc);
  if (SERVO_A_REVERSE) a = -a;
  if (SERVO_B_REVERSE) b = -b;
  if (SERVO_C_REVERSE) c = -c;
  a += SERVO_A_OFFSET; b += SERVO_B_OFFSET; c += SERVO_C_OFFSET;
  return a >= SERVO_MIN_ANGLE && a <= SERVO_MAX_ANGLE &&
         b >= SERVO_MIN_ANGLE && b <= SERVO_MAX_ANGLE &&
         c >= SERVO_MIN_ANGLE && c <= SERVO_MAX_ANGLE;
}

bool insideWorkspace(float x, float y, float z) {
  return x >= X_MIN && x <= X_MAX &&
         y >= Y_MIN && y <= Y_MAX &&
         z >= Z_MIN && z <= Z_MAX;
}

bool validXYZ(float x, float y, float z) {
  float a, b, c;
  return insideWorkspace(x, y, z) && deltaIK(x, y, z, a, b, c);
}

bool moveToXYZ(float x, float y, float z) {
  float a, b, c;
  if (!insideWorkspace(x, y, z) || !deltaIK(x, y, z, a, b, c)) return false;
  servoA.write(constrain((int)round(a), SERVO_MIN_ANGLE, SERVO_MAX_ANGLE));
  servoB.write(constrain((int)round(b), SERVO_MIN_ANGLE, SERVO_MAX_ANGLE));
  servoC.write(constrain((int)round(c), SERVO_MIN_ANGLE, SERVO_MAX_ANGLE));
  targetX = x; targetY = y; targetZ = z;
  return true;
}

// -------------------- Actuators --------------------
void setGripper(int angle) {
  gripperAngle = constrain(angle, GRIPPER_MIN_ANGLE, GRIPPER_MAX_ANGLE);
  servoGripper.write(gripperAngle);
}

void setWrist(int angle) {
  wristAngle = constrain(angle, WRIST_MIN_ANGLE, WRIST_MAX_ANGLE);
  servoWrist.write(wristAngle);
}

// -------------------- LCD --------------------
void lcdMessage(const __FlashStringHelper *a, const __FlashStringHelper *b) {
  lcd.clear();
  lcd.setCursor(0, 0); lcd.print(a);
  lcd.setCursor(0, 1); lcd.print(b);
}

void printPaddedRow(byte row, const char *text) {
  lcd.setCursor(0, row);
  byte n = 0;
  while (text[n] && n < 16) { lcd.print(text[n]); n++; }
  while (n < 16) { lcd.print(' '); n++; }
}

void updateLCD() {
  if (millis() - lastLcdMs < 250) return;
  lastLcdMs = millis();

  char row[17];

  // Row 0 – status
  if (memoryFull) {
    snprintf_P(row, sizeof(row), PSTR("MEM FULL PTS:%d"), eventCount);
  } else if (recording) {
    snprintf_P(row, sizeof(row), PSTR("REC PTS:%d/%d"), eventCount, MAX_EVENTS);
  } else if (playing && paused) {
    snprintf_P(row, sizeof(row), PSTR("PAUSE PTS:%d/%d"), eventCount, MAX_EVENTS);
  } else if (playing) {
    snprintf_P(row, sizeof(row), PSTR("PLAY PTS:%d/%d"), eventCount, MAX_EVENTS);
  } else {
    snprintf_P(row, sizeof(row), PSTR("OFF PTS:%d/%d"), eventCount, MAX_EVENTS);
  }
  printPaddedRow(0, row);

  // Row 1 – position
  snprintf_P(row, sizeof(row), PSTR("X%+4d Y%+4d Z%+4d"),
             (int)round(targetX), (int)round(targetY), (int)round(targetZ));
  printPaddedRow(1, row);

  // Row 2 – step + wrist
  int stepTenths = (int)round(stepSizeMM() * 10.0f);
  snprintf_P(row, sizeof(row), PSTR("STEP:%d.%d W:%03d"),
             stepTenths / 10, abs(stepTenths % 10), wristAngle);
  printPaddedRow(2, row);

  // Row 3 – gripper + mode
  if (fnHeld) {
    snprintf_P(row, sizeof(row), PSTR("G:%03d  FN ACTIVE"), gripperAngle);
  } else if (recording) {
    snprintf_P(row, sizeof(row), PSTR("G:%03d  RECORDING"), gripperAngle);
  } else if (playing && paused) {
    snprintf_P(row, sizeof(row), PSTR("G:%03d  PAUSED"), gripperAngle);
  } else if (playing) {
    snprintf_P(row, sizeof(row), PSTR("G:%03d  PLAYING"), gripperAngle);
  } else if (repeatMode) {
    snprintf_P(row, sizeof(row), PSTR("G:%03d  REPEAT"), gripperAngle);
  } else {
    snprintf_P(row, sizeof(row), PSTR("G:%03d  READY"), gripperAngle);
  }
  printPaddedRow(3, row);
}

// -------------------- Recording helpers --------------------
bool appendEvent(EventType type, int value, float x, float y, float z) {
  if (!recording || playing || paused) return false;
  if (eventCount >= MAX_EVENTS) {
    memoryFull = true;
    recording = false;
    lcdMessage(F("MEMORY FULL"), F("Record stopped"));
    return false;
  }
  if (!validXYZ(x, y, z)) return false;
  events[eventCount].x10  = (int16_t)lroundf(x * 10.0f);
  events[eventCount].y10  = (int16_t)lroundf(y * 10.0f);
  events[eventCount].z10  = (int16_t)lroundf(z * 10.0f);
  events[eventCount].type  = (byte)type;
  events[eventCount].value = (byte)value;
  eventCount++;
  return true;
}

void finalizeMovementSegment() {
  if (recording && manualPositionChanged) {
    appendEvent(EVENT_MOVE, 0, targetX, targetY, targetZ);
  }
  manualPositionChanged = false;
  pendingAxis = '?';
}

void finalizeWristAction() {
  if (recording && wristPositionChanged) {
    appendEvent(EVENT_WRIST, wristAngle, targetX, targetY, targetZ);
  }
  wristPositionChanged = false;
}

void finalizeGripperAction() {
  if (recording && gripperPositionChanged) {
    appendEvent(EVENT_GRIP, gripperAngle, targetX, targetY, targetZ);
  }
  gripperPositionChanged = false;
}

void recordMoveIfNeeded() {
  unsigned long now = millis();
  if (recording && manualPositionChanged && now - lastManualMs >= RECORD_IDLE_FINALIZE_MS) {
    finalizeMovementSegment();
  }
  if (recording && wristPositionChanged && now - lastWristMs >= RECORD_IDLE_FINALIZE_MS) {
    finalizeWristAction();
  }
  if (recording && gripperPositionChanged && now - lastGripperMs >= RECORD_IDLE_FINALIZE_MS) {
    finalizeGripperAction();
  }
}

// -------------------- Manual control --------------------
float stepSizeMM() {
  return 0.2f + stepLevel * 0.2f;
}

float playbackStepDelayMs() {
  float normalized = (float)stepLevel / STEP_LEVEL_MAX;
  return 220.0f - normalized * 190.0f;
}

float playbackStepMM() {
  return 0.4f + stepSizeMM() * 0.6f;
}

void adjustStepLevel(int delta) {
  stepLevel = constrain((int)stepLevel + delta, STEP_LEVEL_MIN, STEP_LEVEL_MAX);
}

bool manualAllowed() {
  return !playing && !paused && motionMode == MODE_IDLE;
}

void manualMove(float dx, float dy, float dz) {
  if (!manualAllowed()) return;
  finalizeWristAction();
  finalizeGripperAction();

  char axis = (dx != 0) ? 'X' : ((dy != 0) ? 'Y' : 'Z');
  if (recording && manualPositionChanged && pendingAxis != '?' && axis != pendingAxis) {
    finalizeMovementSegment();
  }

  float s = stepSizeMM();
  float nx = targetX + dx * s;
  float ny = targetY + dy * s;
  float nz = targetZ + dz * s;

  if (moveToXYZ(nx, ny, nz)) {
    manualPositionChanged = true;
    lastManualMs = millis();
    pendingAxis = axis;
  }
}

void adjustWrist(int delta) {
  if (!manualAllowed()) return;
  int prev = wristAngle;
  setWrist(wristAngle + delta);
  if (wristAngle == prev) return;

  if (recording) {
    if (!wristPositionChanged) finalizeMovementSegment();
    wristPositionChanged = true;
    lastWristMs = millis();
  }
}

void adjustGripper(int delta) {
  if (!manualAllowed()) return;
  int prev = gripperAngle;
  setGripper(gripperAngle + delta);
  if (gripperAngle == prev) return;

  if (recording) {
    if (!gripperPositionChanged) finalizeMovementSegment();
    gripperPositionChanged = true;
    lastGripperMs = millis();
  }
}

// -------------------- Key handling --------------------
void handleKeypad() {
  unsigned long now = millis();
  keypad.getKeys();

  // ----- Track FN key and control LED -----
  fnHeld = false;
  for (byte i = 0; i < LIST_MAX; i++) {
    if (keypad.key[i].kchar == 'F' &&
        (keypad.key[i].kstate == PRESSED || keypad.key[i].kstate == HOLD)) {
      fnHeld = true;
      break;
    }
  }
  digitalWrite(FN_LED_PIN, fnHeld ? HIGH : LOW);   // LED ON while FN is held

  // ----- Process keys -----
  for (byte i = 0; i < LIST_MAX; i++) {
    char k = keypad.key[i].kchar;
    KeyState state = keypad.key[i].kstate;
    byte code = keypad.key[i].kcode;

    // Continuous keys (movement / wrist / gripper / step)
    bool isContinuous = (k == 'X' || k == 'x' || k == 'Y' || k == 'y' ||
                         k == 'Z' || k == 'z');

    if (isContinuous) {
      if (state == IDLE || state == RELEASED) {
        keyRepeatMs[code] = 0;
      } else if ((state == PRESSED || state == HOLD) && manualAllowed()) {
        unsigned long repeatInterval =
          fnHeld && (k == 'Z' || k == 'z') ? STEP_ADJUST_REPEAT_MS : MANUAL_REPEAT_MS;
        if (keyRepeatMs[code] != 0 && now - keyRepeatMs[code] < repeatInterval) continue;
        keyRepeatMs[code] = now;

        if (fnHeld) {
          // FN layer
          if      (k == 'X') adjustWrist(+1);
          else if (k == 'x') adjustWrist(-1);
          else if (k == 'Y') adjustGripper(+2);
          else if (k == 'y') adjustGripper(-2);
          else if (k == 'Z') adjustStepLevel(+1);
          else if (k == 'z') adjustStepLevel(-1);
        } else {
          // Normal movement
          if      (k == 'X') manualMove(+1, 0, 0);
          else if (k == 'x') manualMove(-1, 0, 0);
          else if (k == 'Y') manualMove(0, +1, 0);
          else if (k == 'y') manualMove(0, -1, 0);
          else if (k == 'Z') manualMove(0, 0, +1);
          else if (k == 'z') manualMove(0, 0, -1);
        }
      }
      continue;
    }

    // One-shot keys
    if (!keypad.key[i].stateChanged || state != PRESSED) continue;

    if (k == 'P') {                     // Play/Pause or Repeat
      if (fnHeld) {
        repeatMode = !repeatMode;
        lcdMessage(repeatMode ? F("REPEAT ON") : F("REPEAT OFF"), F("Playback setting"));
      } else {
        togglePause();
      }
    }
    else if (k == 'S') {                // Stop or Record
      if (fnHeld) {
        // Toggle recording
        if (!recording) {
          if (playing) stopPlayback();
          eventCount = 0;
          memoryFull = false;
          recording = true;
          manualPositionChanged = false;
          wristPositionChanged = false;
          gripperPositionChanged = false;
          pendingAxis = '?';
          recordingStartWristAngle = wristAngle;
          recordingStartGripperAngle = gripperAngle;
          playbackStartWristPending = false;
          playbackStartGripperPending = false;
          appendEvent(EVENT_MOVE, 0, targetX, targetY, targetZ);
          lcdMessage(F("RECORDING ON"), F("Starting pose saved"));
        } else {
          finalizeMovementSegment();
          finalizeWristAction();
          finalizeGripperAction();
          recording = false;
          lcdMessage(F("RECORDING STOP"), F("Sequence saved"));
        }
      } else {
        // Normal Stop
        finalizeMovementSegment();
        finalizeWristAction();
        finalizeGripperAction();
        stopPlayback();
        recording = false;
        lcdMessage(F("STOPPED"), F("Ready"));
      }
    }
  }

  recordMoveIfNeeded();
}

// -------------------- Playback --------------------
void beginPlayback() {
  if (recording) {
    finalizeMovementSegment();
    finalizeWristAction();
    finalizeGripperAction();
    recording = false;
  }
  if (!eventCount) {
    lcdMessage(F("NO RECORDING"), F("Record first"));
    return;
  }
  playing = true;
  paused = false;
  playbackIndex = 0;
  motionMode = MODE_IDLE;
  playbackStartWristPending = true;
  playbackStartGripperPending = true;
  lcdMessage(F("PLAYBACK START"), F("Sequence running"));
}

void stopPlayback() {
  playing = false;
  paused = false;
  motionMode = MODE_IDLE;
  playbackStartWristPending = false;
  playbackStartGripperPending = false;
}

void togglePause() {
  if (playing) {
    paused = !paused;
    lcdMessage(paused ? F("PLAYBACK PAUSED") : F("PLAYBACK RESUMED"),
               paused ? F("Press Play") : F("Continuing"));
  } else {
    beginPlayback();
  }
}

void beginEvent(byte idx) {
  if (idx >= eventCount) {
    playing = false;
    motionMode = MODE_IDLE;
    return;
  }
  Event &e = events[idx];
  float eventX = e.x10 / 10.0f;
  float eventY = e.y10 / 10.0f;
  float eventZ = e.z10 / 10.0f;

  if (!validXYZ(eventX, eventY, eventZ)) {
    stopPlayback();
    lcdMessage(F("INVALID EVENT"), F("Check geometry"));
    return;
  }

  moveStartX = targetX; moveStartY = targetY; moveStartZ = targetZ;
  moveEndX   = eventX;  moveEndY   = eventY;  moveEndZ   = eventZ;
  float dx = moveEndX - moveStartX;
  float dy = moveEndY - moveStartY;
  float dz = moveEndZ - moveStartZ;
  moveDistance = sqrt(dx*dx + dy*dy + dz*dz);
  moveProgress = 0;

  if (moveDistance < 0.5f) {
    motionMode = MODE_ARRIVAL_SETTLE;
    modeStartMs = millis();
  } else {
    motionMode = MODE_TRAVEL;
    lastStepMs = 0;
  }
}

void nextEvent() {
  playbackIndex++;
  if (playbackIndex >= eventCount) {
    if (repeatMode) {
      playbackIndex = 0;
      playbackStartWristPending = true;
      playbackStartGripperPending = true;
    } else {
      playing = false;
      motionMode = MODE_IDLE;
      lcdMessage(F("PLAYBACK DONE"), F("Sequence ended"));
      return;
    }
  }
  motionMode = MODE_IDLE;
}

void updatePlayback() {
  if (!playing || paused) return;
  unsigned long now = millis();

  if (motionMode == MODE_IDLE) {
    beginEvent(playbackIndex);
    return;
  }

  if (motionMode == MODE_TRAVEL) {
    unsigned long stepDelay = (unsigned long)playbackStepDelayMs();
    if (now - lastStepMs < stepDelay) return;
    lastStepMs = now;

    float stepFactor = playbackStepMM() / (moveDistance > 0.1f ? moveDistance : 0.1f);
    if (stepFactor < 0.02f) stepFactor = 0.02f;
    moveProgress += stepFactor;
    if (moveProgress > 1.0f) moveProgress = 1.0f;

    float x = moveStartX + (moveEndX - moveStartX) * moveProgress;
    float y = moveStartY + (moveEndY - moveStartY) * moveProgress;
    float z = moveStartZ + (moveEndZ - moveStartZ) * moveProgress;

    if (!moveToXYZ(x, y, z)) {
      stopPlayback();
      lcdMessage(F("PATH ERROR"), F("Playback stopped"));
      return;
    }
    if (moveProgress >= 1.0f) {
      motionMode = MODE_ARRIVAL_SETTLE;
      modeStartMs = now;
    }
    return;
  }

  if (motionMode == MODE_ARRIVAL_SETTLE) {
    if (now - modeStartMs < WAYPOINT_SETTLE_MS) return;
    Event &e = events[playbackIndex];

    if (e.type == EVENT_GRIP) {
      int desired = constrain(e.value, GRIPPER_MIN_ANGLE, GRIPPER_MAX_ANGLE);
      if (desired != gripperAngle) setGripper(desired);
      actionSettleDurationMs = GRIPPER_SETTLE_MS;
      modeStartMs = now;
      motionMode = MODE_ACTION_SETTLE;
    }
    else if (e.type == EVENT_WRIST) {
      int desired = constrain(e.value, WRIST_MIN_ANGLE, WRIST_MAX_ANGLE);
      if (desired != wristAngle) setWrist(desired);
      actionSettleDurationMs = WRIST_SETTLE_MS;
      modeStartMs = now;
      motionMode = MODE_ACTION_SETTLE;
    }
    else if (playbackIndex == 0 &&
             (playbackStartWristPending || playbackStartGripperPending)) {
      if (playbackStartWristPending) {
        playbackStartWristPending = false;
        if (wristAngle != recordingStartWristAngle) {
          setWrist(recordingStartWristAngle);
          actionSettleDurationMs = WRIST_SETTLE_MS;
          modeStartMs = now;
          motionMode = MODE_ACTION_SETTLE;
          return;
        }
      }
      if (playbackStartGripperPending) {
        playbackStartGripperPending = false;
        if (gripperAngle != recordingStartGripperAngle) {
          setGripper(recordingStartGripperAngle);
          actionSettleDurationMs = GRIPPER_SETTLE_MS;
          modeStartMs = now;
          motionMode = MODE_ACTION_SETTLE;
          return;
        }
      }
      nextEvent();
    }
    else {
      nextEvent();
    }
    return;
  }

  if (motionMode == MODE_ACTION_SETTLE) {
    if (now - modeStartMs >= actionSettleDurationMs) {
      if (playbackIndex == 0 && playbackStartGripperPending) {
        playbackStartGripperPending = false;
        if (gripperAngle != recordingStartGripperAngle) {
          setGripper(recordingStartGripperAngle);
          actionSettleDurationMs = GRIPPER_SETTLE_MS;
          modeStartMs = now;
          return;
        }
      }
      nextEvent();
    }
  }
}

// -------------------- Setup / Loop --------------------
void setup() {
  pinMode(FN_LED_PIN, OUTPUT);
  digitalWrite(FN_LED_PIN, LOW);

  keypad.setDebounceTime(DEBOUNCE_MS);
  keypad.setHoldTime(MANUAL_REPEAT_MS);

  servoA.attach(SERVO_A_PIN);
  servoB.attach(SERVO_B_PIN);
  servoC.attach(SERVO_C_PIN);
  servoGripper.attach(GRIPPER_PIN);
  servoWrist.attach(WRIST_PIN);

  Wire.begin();
  lcd.init();
  lcd.backlight();

  setGripper(GRIPPER_START_ANGLE);
  setWrist(WRIST_START_ANGLE);

  lcdMessage(F("EAZY DELTA 5AX"), F("3x3 + FN ready"));
  delay(800);

  if (!moveToXYZ(targetX, targetY, targetZ)) {
    lcdMessage(F("IK/ANGLE ERROR"), F("Check geometry"));
  } else {
    lcdMessage(F("ROBOT READY"), F("Manual mode"));
  }
}

void loop() {
  handleKeypad();
  updatePlayback();
  updateLCD();
}