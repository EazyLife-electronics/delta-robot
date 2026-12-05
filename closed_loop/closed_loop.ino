/*
  EAZY LIFE - 5-servo Delta Pick-and-Place Robot (CLOSED-LOOP SUPERVISOR)
  Arduino Nano ATmega328P

  Files:  config.h      geometry, servo calibration and motion settings
          kinematics.h  IK + microsecond servo output + feedback targets
          feedback.h    nonblocking MG996R feedback monitor
          motion.h      synchronized jerk-limited S-curve moves
          ui_lcd.h      optional low-traffic LCD layer

  3x3 keypad + FN layer, continuous gripper, record / playback.
  Pins: see config.h  (keypad rows D2,D4,D7  cols D8,D11,D12  LCD I2C A4/A5)
*/

#include <Servo.h>
#include <Keypad.h>
#include <math.h>

#include "config.h"
#include "kinematics.h"
#include "feedback.h"  // Closed-loop monitor module; not activated until calibration
#include "motion.h"
#include "ui_lcd.h"

// -------------------- Keypad --------------------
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

// -------------------- State --------------------
byte stepLevel = 2;

enum EventType : byte { EVENT_MOVE, EVENT_GRIP, EVENT_WRIST };
struct Event {
  int16_t x10, y10, z10;
  byte type;
  byte value;   // grip / wrist angle
};
Event events[MAX_EVENTS];
byte eventCount = 0, playbackIndex = 0;
byte playbackSegmentEndIndex = 0;

// Coalesce only forward points on the same recorded straight line.
// Stored coordinates have 0.1 mm resolution, so keep the tolerance tight.
byte findCollinearSegmentEnd(byte firstIndex, float sx, float sy, float sz,
                             float &endX, float &endY, float &endZ) {
  byte lastIndex = firstIndex;
  if (firstIndex == 0 || events[firstIndex].type != EVENT_MOVE) return lastIndex;

  float dx = endX - sx, dy = endY - sy, dz = endZ - sz;
  float lineLength = sqrtf(dx*dx + dy*dy + dz*dz);
  if (lineLength < 0.5f) return lastIndex;

  float ux = dx / lineLength, uy = dy / lineLength, uz = dz / lineLength;
  float lastProjection = lineLength;
  const float LINE_TOLERANCE_MM = 0.12f;

  for (byte i = firstIndex + 1; i < eventCount; i++) {
    if (events[i].type != EVENT_MOVE) break;

    float px = events[i].x10 / 10.0f - sx;
    float py = events[i].y10 / 10.0f - sy;
    float pz = events[i].z10 / 10.0f - sz;
    float projection = px*ux + py*uy + pz*uz;
    if (projection <= lastProjection + 0.05f) break;

    float cx = px - projection*ux;
    float cy = py - projection*uy;
    float cz = pz - projection*uz;
    float crossTrack = sqrtf(cx*cx + cy*cy + cz*cz);
    if (crossTrack > LINE_TOLERANCE_MM) break;

    lastIndex = i;
    lastProjection = projection;
    endX = events[i].x10 / 10.0f;
    endY = events[i].y10 / 10.0f;
    endZ = events[i].z10 / 10.0f;
  }
  return lastIndex;
}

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

enum MotionMode : byte { MODE_IDLE, MODE_TRAVEL, MODE_ARRIVAL_SETTLE, MODE_ACTION_SETTLE };
MotionMode motionMode = MODE_IDLE;
bool homed=false, gotoActive=false, gotoPending=false;
bool playAfterHoming=false, playNeedsHomeAfterGoto=false, gotoTargetIsHome=false;
float pendingGotoX=0,pendingGotoY=0,pendingGotoZ=0;
unsigned long gotoLastTickMs=0;
void beginPlayback();
bool startGoto(float x,float y,float z);
void startPendingGoto();
const byte RAMP_NONE=0, RAMP_PAUSE=1, RAMP_RESUME=2, RAMP_STOP=3;
byte playbackRampMode=RAMP_NONE;
float playbackRampStartRate=1.0f;
unsigned long playbackRampStartMs=0;
float playbackClockRemainderMs=0.0f;
bool supervisorFaultLatched = false;
int8_t supervisorFaultAxis = -1;

float jogDir[3]={0,0,0}, jogVel[3]={0,0,0}, jogAcc[3]={0,0,0};
unsigned long lastJogMs=0;
bool jogRequireRelease=false;
bool jogBlocked[3]={false,false,false};
int8_t jogBlockedDirection[3]={0,0,0};
void jogHardStop();
float moveStartX, moveStartY, moveStartZ;
unsigned long lastTickMs = 0, modeStartMs = 0;
unsigned long lastManualMs = 0, lastWristMs = 0, lastGripperMs = 0, lastLcdMs = 0;
unsigned long keyRepeatMs[9] = {0};

// -------------------- Step / speed helpers --------------------
float jogSpeedMMs() {
  return JOG_SPEED_MIN_MMS + (JOG_SPEED_MAX_MMS-JOG_SPEED_MIN_MMS)*((float)stepLevel/STEP_LEVEL_MAX);
}

// Playback cruise speed, mm/s (the same step level now sets manual step AND playback speed)
float playbackSpeedMMs() {
  return PLAY_SPEED_MIN_MMS +
         (PLAY_SPEED_MAX_MMS - PLAY_SPEED_MIN_MMS) * ((float)stepLevel / STEP_LEVEL_MAX);
}

void adjustStepLevel(int delta) {
  stepLevel = constrain((int)stepLevel + delta, STEP_LEVEL_MIN, STEP_LEVEL_MAX);
}

// -------------------- LCD content --------------------
void buildLcdRow(byte r, char *out) {          // out must hold 17 chars
  switch (r) {
    case 0:
      if (supervisorFaultLatched)    snprintf_P(out, 17, PSTR("FAULT AXIS %c"), (char)('A'+supervisorFaultAxis));
      else if (gotoActive || gotoPending) snprintf_P(out, 17, PSTR("MOVING TO POSE"));
      else if (memoryFull)           snprintf_P(out, 17, PSTR("MEM FULL PTS:%d"), eventCount);
      else if (recording)            snprintf_P(out, 17, PSTR("REC PTS:%d/%d"), eventCount, MAX_EVENTS);
      else if (playing && paused)    snprintf_P(out, 17, PSTR("PAUSE PTS:%d/%d"), eventCount, MAX_EVENTS);
      else if (playing)              snprintf_P(out, 17, PSTR("PLAY PTS:%d/%d"), eventCount, MAX_EVENTS);
      else                           snprintf_P(out, 17, PSTR("OFF PTS:%d/%d"), eventCount, MAX_EVENTS);
      break;
    case 1:   // X and Y  (Z moved to row 2: the old single row was 17 chars and lost its last digit)
      snprintf_P(out, 17, PSTR("X%+4d Y%+4d"), (int)round(targetX), (int)round(targetY));
      break;
    case 2: {
      snprintf_P(out, 17, PSTR("Z%+4d V%2d W%03d"), (int)round(targetZ), (int)round(jogSpeedMMs()), wristAngle);
      break;
    }
    default:
      if (fnHeld)                    snprintf_P(out, 17, PSTR("G:%03d  FN ACTIVE"), gripperAngle);
      else if (recording)            snprintf_P(out, 17, PSTR("G:%03d  RECORDING"), gripperAngle);
      else if (playing && paused)    snprintf_P(out, 17, PSTR("G:%03d  PAUSED"), gripperAngle);
      else if (playing)              snprintf_P(out, 17, PSTR("G:%03d  PLAYING"), gripperAngle);
      else if (repeatMode)           snprintf_P(out, 17, PSTR("G:%03d  REPEAT"), gripperAngle);
      else                           snprintf_P(out, 17, PSTR("G:%03d  READY"), gripperAngle);
  }
}

// At most ONE row is written per call, and only if its text changed.
void updateLCD() {
  if (lcdMessageActive()) return;
  if (!LCD_UPDATE_DURING_TRAVEL && (motionMode == MODE_TRAVEL || gotoActive)) return;
  unsigned long now = millis();
  if (now - lastLcdMs < LCD_ROW_INTERVAL_MS) return;
  lastLcdMs = now;

  static byte nextRow = 0;
  char text[17];
  for (byte i = 0; i < 4; i++) {
    byte r = (nextRow + i) & 3;
    buildLcdRow(r, text);
    if (lcdRow(r, text)) { nextRow = (r + 1) & 3; return; }
  }
}

// -------------------- Feedback safety supervisor --------------------
// A calibrated-axis fault freezes new trajectory commands. Servo outputs stay
// attached and retain their last pulse command; we do not detach a loaded arm.
void updateSafetySupervisor() {
  if (supervisorFaultLatched) return;
  int8_t faultAxis = feedbackFaultAxis();
  if (faultAxis < 0) return;

  supervisorFaultLatched = true;
  supervisorFaultAxis = faultAxis;
  playing = false;
  paused = false;
  recording = false;
  motionMode = MODE_IDLE;
  playbackStartWristPending = false;
  playbackStartGripperPending = false;
  gotoActive=false; gotoPending=false; playAfterHoming=false; playNeedsHomeAfterGoto=false;
  playbackRampMode=RAMP_NONE; playbackClockRemainderMs=0.0f;
  jogHardStop();
  digitalWrite(FN_LED_PIN, HIGH);

  Serial.print(F("SAFETY STOP: axis "));
  Serial.println((char)('A' + faultAxis));
  lcdMessage(F("SERVO FEEDBACK"), faultAxis == 0 ? F("AXIS A FAULT") :
             (faultAxis == 1 ? F("AXIS B FAULT") : F("AXIS C FAULT")));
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
  if (recording && manualPositionChanged) appendEvent(EVENT_MOVE, 0, targetX, targetY, targetZ);
  manualPositionChanged = false;
  pendingAxis = '?';
}

void finalizeWristAction() {
  if (recording && wristPositionChanged) appendEvent(EVENT_WRIST, wristAngle, targetX, targetY, targetZ);
  wristPositionChanged = false;
}

void finalizeGripperAction() {
  if (recording && gripperPositionChanged) appendEvent(EVENT_GRIP, gripperAngle, targetX, targetY, targetZ);
  gripperPositionChanged = false;
}

void recordMoveIfNeeded() {
  unsigned long now = millis();
  if (recording && manualPositionChanged && now - lastManualMs >= RECORD_IDLE_FINALIZE_MS) finalizeMovementSegment();
  if (recording && wristPositionChanged && now - lastWristMs >= RECORD_IDLE_FINALIZE_MS)   finalizeWristAction();
  if (recording && gripperPositionChanged && now - lastGripperMs >= RECORD_IDLE_FINALIZE_MS) finalizeGripperAction();
}

// -------------------- Manual control: velocity-mode jog --------------------
bool manualAllowed() { return !supervisorFaultLatched && !playing && !paused && motionMode==MODE_IDLE && !gotoActive; }
bool jogAtRest() { return jogVel[0]==0.0f && jogVel[1]==0.0f && jogVel[2]==0.0f; }
void jogHardStop() {
  for(byte i=0;i<3;i++) { jogVel[i]=0; jogAcc[i]=0; jogDir[i]=0; jogBlocked[i]=false; jogBlockedDirection[i]=0; }
  jogRequireRelease=true;
}
void jogSlew(byte i,float desired,float dt) {
  float e=desired-jogVel[i], a=jogAcc[i]; if(e==0.0f && a==0.0f) return;
  float dir=(e>=0.0f)?1.0f:-1.0f, aNext=fabsf(a)+JOG_JERK_MMS3*dt;
  if(aNext>JOG_ACCEL_MMS2) aNext=JOG_ACCEL_MMS2;
  float aDes=dir*JOG_ACCEL_MMS2;
  if(a*dir>0.0f) { float gain=0.5f*(fabsf(a)+aNext)*dt+(aNext*aNext)/(2.0f*JOG_JERK_MMS3); if(gain>=fabsf(e)) aDes=0.0f; }
  float da=aDes-a, maxDa=JOG_JERK_MMS3*dt; if(da>maxDa) da=maxDa; if(da<-maxDa) da=-maxDa;
  jogAcc[i]+=da; jogVel[i]+=jogAcc[i]*dt;
  float e2=desired-jogVel[i]; bool crossed=(e>0 && e2<=0)||(e<0 && e2>=0);
  if(crossed || (fabsf(e2)<0.1f && fabsf(jogAcc[i])<20.0f)) { jogVel[i]=desired; jogAcc[i]=0; }
}
void updateJog() {
  unsigned long now=millis(); if(now-lastJogMs<MOTION_TICK_MS) return;
  float dt=(now-lastJogMs)/1000.0f; if(dt>0.05f) dt=0.05f; lastJogMs=now;
  if(!manualAllowed()) { jogHardStop(); return; }
  // Decelerate through the normal position-integration path. Do not start
  // the queued goto until the final jog displacement has been commanded.
  if(gotoPending) {
    for(byte i=0;i<3;i++) jogSlew(i,0.0f,dt);
    if(jogAtRest()) { startPendingGoto(); return; }
  }
  if(!homed) {
    if(jogDir[0]!=0 || jogDir[1]!=0 || jogDir[2]!=0) startGoto(HOME_X,HOME_Y,HOME_Z);
    return;
  }
  bool starting=jogAtRest() && (jogDir[0]!=0 || jogDir[1]!=0 || jogDir[2]!=0);
  if(starting && recording) { finalizeWristAction(); finalizeGripperAction(); }
  float speed=jogSpeedMMs();
  for(byte i=0;i<3;i++) {
    if(jogBlocked[i]) { int8_t d=(jogDir[i]>0)?1:((jogDir[i]<0)?-1:0); if(d==0 || d!=jogBlockedDirection[i]) { jogBlocked[i]=false; jogBlockedDirection[i]=0; } }
    jogSlew(i,jogBlocked[i]?0.0f:jogDir[i]*speed,dt);
  }
  if(jogAtRest()) return;
  byte n=0; char axis='?'; if(jogDir[0]!=0){n++;axis='X';} if(jogDir[1]!=0){n++;axis='Y';} if(jogDir[2]!=0){n++;axis='Z';} if(n>1) axis='M';
  if(n>0) { if(recording && manualPositionChanged && pendingAxis!='?' && axis!=pendingAxis) finalizeMovementSegment(); pendingAxis=axis; }
  float ox=targetX,oy=targetY,oz=targetZ; float cand[3]={ox+jogVel[0]*dt,oy+jogVel[1]*dt,oz+jogVel[2]*dt};
  if(!moveToXYZ(cand[0],cand[1],cand[2])) {
    float p[3]={ox,oy,oz};
    for(byte i=0;i<3;i++) { float t[3]={p[0],p[1],p[2]}; t[i]=cand[i]; if(moveToXYZ(t[0],t[1],t[2])) p[i]=cand[i]; else { if(jogDir[i]!=0){jogBlocked[i]=true;jogBlockedDirection[i]=(jogDir[i]>0)?1:-1;} jogVel[i]=0;jogAcc[i]=0; } }
  }
  if(targetX!=ox || targetY!=oy || targetZ!=oz) { manualPositionChanged=true; lastManualMs=now; }
}

void adjustWrist(int delta) {
  if (!manualAllowed() || !jogAtRest()) return;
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
  if (!manualAllowed() || !jogAtRest()) return;
  int prev = gripperAngle;
  setGripper(gripperAngle + delta);
  if (gripperAngle == prev) return;
  if (recording) {
    if (!gripperPositionChanged) finalizeMovementSegment();
    gripperPositionChanged = true;
    lastGripperMs = millis();
  }
}

// -------------------- Playback --------------------
void stopPlayback() {
  jogHardStop();
  playing = false;
  paused = false;
  motionMode = MODE_IDLE;
  playbackRampMode=RAMP_NONE; playbackClockRemainderMs=0.0f;
  playbackStartWristPending = false;
  playbackStartGripperPending = false;
}

bool validLinearPath(float x0,float y0,float z0,float x1,float y1,float z1) {
  for(byte i=1;i<=8;i++) {
    float t=(float)i/9.0f;
    if(!validXYZ(x0+(x1-x0)*t,y0+(y1-y0)*t,z0+(z1-z0)*t)) return false;
  }
  return true;
}

bool startGoto(float x,float y,float z) {
  if(supervisorFaultLatched || playing || paused || gotoActive || !jogAtRest()) return false;
  if(!validXYZ(x,y,z)) { lcdMessage(F("POSE INVALID"),F("Check config.h")); return false; }
  float sx=homed?targetX:PARK_X, sy=homed?targetY:PARK_Y, sz=homed?targetZ:PARK_Z;
  if(!validLinearPath(sx,sy,sz,x,y,z)) { lcdMessage(F("GOTO PATH BAD"),F("Check HOME/PARK")); return false; }
  if(recording) { finalizeMovementSegment(); finalizeWristAction(); finalizeGripperAction(); recording=false; }
  jogHardStop();
  if(!homed) {
    // First servo pulse is the assumed PARK pose; physically park the arm before power-up.
    if(!moveToXYZ(PARK_X,PARK_Y,PARK_Z)) { lcdMessage(F("PARK INVALID"),F("Check config.h")); return false; }
    homed=true;
  }
  gotoTargetIsHome=fabsf(x-HOME_X)<0.001f && fabsf(y-HOME_Y)<0.001f && fabsf(z-HOME_Z)<0.001f;
  motionPlan(targetX,targetY,targetZ,x,y,z,GOTO_SPEED_MMS,GOTO_ACCEL_MMS2,GOTO_JERK_MMS3,millis());
  gotoActive=true; gotoLastTickMs=0;
  return true;
}

void requestGoto(float x,float y,float z,const __FlashStringHelper *line1) {
  if(supervisorFaultLatched || playing || paused || gotoActive || gotoPending) return;
  if(!validXYZ(x,y,z)) { lcdMessage(F("POSE INVALID"),F("Check config.h")); return; }
  pendingGotoX=x; pendingGotoY=y; pendingGotoZ=z; gotoPending=true;
  jogDir[0]=jogDir[1]=jogDir[2]=0.0f;
  if(jogAtRest()) startPendingGoto();
  else lcdMessage(F("SLOWING DOWN"),line1);
}

void startPendingGoto() {
  if(!gotoPending || !jogAtRest()) return;
  float x=pendingGotoX,y=pendingGotoY,z=pendingGotoZ; gotoPending=false;
  if(startGoto(x,y,z)) lcdMessage(gotoTargetIsHome?F("GOING HOME"):F("GOING TO PARK"),F("STOP key aborts"));
}

void updateGoto() {
  if(!gotoActive) return;
  unsigned long now=millis(); if(now-gotoLastTickMs<MOTION_TICK_MS) return;
  gotoLastTickMs=now;
  float x,y,z; bool done=motionSample((now-mv.t0)/1000.0f,x,y,z);
  if(!moveToXYZ(x,y,z)) { gotoActive=false; playAfterHoming=false; playNeedsHomeAfterGoto=false; lcdMessage(F("GOTO ERROR"),F("Stopped")); return; }
  if(done) {
    gotoActive=false; lcdMessage(F("POSE REACHED"),F("Ready"));
    if(playAfterHoming) {
      if(playNeedsHomeAfterGoto && !gotoTargetIsHome) {
        playNeedsHomeAfterGoto=false;
        if(startGoto(HOME_X,HOME_Y,HOME_Z)) { playAfterHoming=true; lcdMessage(F("HOMING..."),F("Play starts after")); }
        else { playAfterHoming=false; lcdMessage(F("HOME FAILED"),F("Play cancelled")); }
      } else { playAfterHoming=false; beginPlayback(); }
    }
  }
}

bool playbackPathPreflight() {
  float sx=targetX, sy=targetY, sz=targetZ;
  for(byte i=0;i<eventCount;i++) {
    float ex=events[i].x10/10.0f, ey=events[i].y10/10.0f, ez=events[i].z10/10.0f;
    if(!validXYZ(ex,ey,ez) || !validLinearPath(sx,sy,sz,ex,ey,ez)) return false;
    sx=ex; sy=ey; sz=ez;
  }
  if(repeatMode && eventCount>1) {
    float fx=events[0].x10/10.0f, fy=events[0].y10/10.0f, fz=events[0].z10/10.0f;
    if(!validLinearPath(sx,sy,sz,fx,fy,fz)) return false;
  }
  return true;
}

void beginPlayback() {
  if (supervisorFaultLatched) {
    lcdMessage(F("SERVO FAULT"), F("Power cycle reset"));
    return;
  }
  if(gotoPending) {
    jogDir[0]=jogDir[1]=jogDir[2]=0.0f; jogRequireRelease=true;
    playAfterHoming=true;
    playNeedsHomeAfterGoto=!(fabsf(pendingGotoX-HOME_X)<0.001f && fabsf(pendingGotoY-HOME_Y)<0.001f && fabsf(pendingGotoZ-HOME_Z)<0.001f);
    return;
  }
  if(gotoActive) { jogHardStop(); playAfterHoming=true; playNeedsHomeAfterGoto=!gotoTargetIsHome; return; }
  jogHardStop();
  if(!homed) {
    if(startGoto(HOME_X,HOME_Y,HOME_Z)) { playAfterHoming=true; playNeedsHomeAfterGoto=false; lcdMessage(F("HOMING..."),F("Play starts after")); }
    return;
  }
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
  if(!playbackPathPreflight()) {
    lcdMessage(F("PATH INVALID"),F("Playback refused"));
    return;
  }
  playbackRampMode=RAMP_NONE; playbackClockRemainderMs=0.0f;
  playing = true;
  paused = false;
  playbackIndex = 0;
  motionMode = MODE_IDLE;
  playbackStartWristPending = true;
  playbackStartGripperPending = true;
  lcdMessage(F("PLAYBACK START"), F("Sequence running"));
}

// Seventh-order smootherstep has zero first three derivatives at both endpoints.
float smoothStep7(float u) {
  if(u<=0.0f) return 0.0f; if(u>=1.0f) return 1.0f;
  float u2=u*u, u4=u2*u2;
  return u4*(35.0f+u*(-84.0f+u*(70.0f-20.0f*u)));
}
float playbackClockRate(unsigned long now) {
  if(playbackRampMode==RAMP_NONE) return paused?0.0f:1.0f;
  float u=(float)(now-playbackRampStartMs)/(float)PLAYBACK_RAMP_MS;
  float blend=smoothStep7(u), endRate=(playbackRampMode==RAMP_RESUME)?1.0f:0.0f;
  return playbackRampStartRate+(endRate-playbackRampStartRate)*blend;
}
void startPlaybackRamp(byte mode,float currentRate,unsigned long now) {
  playbackRampMode=mode; playbackRampStartRate=constrain(currentRate,0.0f,1.0f); playbackRampStartMs=now;
}
bool requestPlaybackStop() {
  if(!playing) return false;
  if(playbackRampMode==RAMP_STOP) return true;
  if(paused || (motionMode!=MODE_TRAVEL && playbackRampMode==RAMP_NONE)) { stopPlayback(); return false; }
  unsigned long now=millis(); float rate=playbackClockRate(now);
  if(rate<=0.001f) { stopPlayback(); return false; }
  paused=false; startPlaybackRamp(RAMP_STOP,rate,now); return true;
}
void togglePause() {
  if(!playing) { beginPlayback(); return; }
  if(playbackRampMode==RAMP_STOP) return;
  unsigned long now=millis();
  bool targetPaused=(playbackRampMode==RAMP_PAUSE)||(playbackRampMode==RAMP_NONE && paused);
  bool requestPause=!targetPaused;
  float rate=playbackClockRate(now); paused=false;
  startPlaybackRamp(requestPause?RAMP_PAUSE:RAMP_RESUME,rate,now);
  lcdMessage(requestPause?F("PAUSING..."):F("RESUMING..."),F("Smooth motion ramp"));
}

void beginEvent(byte idx) {
  if (idx >= eventCount) {
    playing = false; paused=false;
    playbackRampMode=RAMP_NONE; playbackClockRemainderMs=0.0f;
    motionMode = MODE_IDLE;
    return;
  }
  Event &e = events[idx];
  float ex = e.x10 / 10.0f, ey = e.y10 / 10.0f, ez = e.z10 / 10.0f;
  playbackSegmentEndIndex = idx;

  if (!validXYZ(ex, ey, ez)) {
    stopPlayback();
    lcdMessage(F("INVALID EVENT"), F("Check geometry"));
    return;
  }

  moveStartX = targetX; moveStartY = targetY; moveStartZ = targetZ;
  playbackSegmentEndIndex = findCollinearSegmentEnd(
    idx, moveStartX, moveStartY, moveStartZ, ex, ey, ez);
  motionPlan(moveStartX, moveStartY, moveStartZ, ex, ey, ez,
             playbackSpeedMMs(), PLAY_ACCEL_MMS2, PLAY_JERK_MMS3, millis());
  servoDemandReset();

  if (mv.dist < 0.5f) {
    motionMode = MODE_ARRIVAL_SETTLE;
    modeStartMs = millis();
  } else {
    motionMode = MODE_TRAVEL;
    lastTickMs = 0;                 // first tick happens immediately
  }
}

void nextEvent() {
  playbackIndex = playbackSegmentEndIndex + 1;
  if (playbackIndex >= eventCount) {
    if (repeatMode) {
      playbackIndex = 0;
      playbackStartWristPending = true;
      playbackStartGripperPending = true;
    } else {
      playing = false; paused=false;
      playbackRampMode=RAMP_NONE; playbackClockRemainderMs=0.0f;
      motionMode = MODE_IDLE;
      lcdMessage(F("PLAYBACK DONE"), F("Sequence ended"));
      return;
    }
  }
  motionMode = MODE_IDLE;
}

void updatePlayback() {
  static unsigned long lastCallMs = 0;
  unsigned long now = millis();
  unsigned long dt = now-lastCallMs; lastCallMs=now;
  if(!playing) return;
  float rate=playbackClockRate(now);
  float scaledFloat=(float)dt*rate+playbackClockRemainderMs;
  unsigned long scaledDt=(unsigned long)scaledFloat;
  playbackClockRemainderMs=scaledFloat-(float)scaledDt;
  unsigned long frozenDt=dt-scaledDt;
  mv.t0+=frozenDt; modeStartMs+=frozenDt;
  if(playbackRampMode!=RAMP_NONE && now-playbackRampStartMs>=PLAYBACK_RAMP_MS) {
    byte completed=playbackRampMode; playbackRampMode=RAMP_NONE; playbackClockRemainderMs=0.0f;
    if(completed==RAMP_PAUSE) { paused=true; lcdMessage(F("PLAYBACK PAUSED"),F("Press Play")); }
    else if(completed==RAMP_RESUME) { paused=false; lcdMessage(F("PLAYBACK RESUMED"),F("Continuing")); }
    else if(completed==RAMP_STOP) { stopPlayback(); lcdMessage(F("STOPPED"),F("Ready")); return; }
  }
  if(paused) return;

  if (motionMode == MODE_IDLE) {
    beginEvent(playbackIndex);
    return;
  }

  if (motionMode == MODE_TRAVEL) {
    if (now - lastTickMs < MOTION_TICK_MS) return;
    lastTickMs = now;

    float x, y, z;
    bool done = motionSample((now - mv.t0) / 1000.0f, x, y, z);
    if (!moveToXYZ(x, y, z)) {
      stopPlayback();
      lcdMessage(F("PATH ERROR"), F("Playback stopped"));
      return;
    }
    if (done) {
      servoDemandReport();
      motionMode = MODE_ARRIVAL_SETTLE;
      modeStartMs = now;
    }
    return;
  }

  if (motionMode == MODE_ARRIVAL_SETTLE) {
    if (now - modeStartMs < WAYPOINT_SETTLE_MS) return;

    // With all three axes calibrated and commanded, verify actual arrival.
    // Legacy timing remains available until complete feedback calibration exists.
    byte groupAction = feedbackGetGroupAction();
    if (groupAction == FEEDBACK_GROUP_HOLD) {
      if (now - modeStartMs < WAYPOINT_SETTLE_MS + FEEDBACK_ARRIVAL_TIMEOUT_MS) return;

      byte worstAxis = 0;
      float worstError = feedbackMaxTrackingError(worstAxis);
      Serial.print(F("ARRIVAL TIMEOUT: axis "));
      Serial.print((char)('A' + worstAxis));
      Serial.print(F(" error "));
      Serial.println(worstError, 1);
      stopPlayback();
      lcdMessage(F("ARRIVAL TIMEOUT"),
                 worstAxis == 0 ? F("AXIS A LAGGING") :
                 (worstAxis == 1 ? F("AXIS B LAGGING") : F("AXIS C LAGGING")));
      return;
    }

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
    else if (playbackIndex == 0 && (playbackStartWristPending || playbackStartGripperPending)) {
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

// -------------------- Key handling --------------------
void handleKeypad() {
  unsigned long now = millis();
  keypad.getKeys();

  fnHeld = false;
  for (byte i = 0; i < LIST_MAX; i++) {
    if (keypad.key[i].kchar == 'F' &&
        (keypad.key[i].kstate == PRESSED || keypad.key[i].kstate == HOLD)) {
      fnHeld = true;
      break;
    }
  }
  digitalWrite(FN_LED_PIN, (fnHeld || supervisorFaultLatched || gotoActive || gotoPending) ? HIGH : LOW);

  float jx=0,jy=0,jz=0; bool anyJogKeyDown=false;
  bool downXp=false,downXn=false,downZp=false,downZn=false;
  for(byte i=0;i<LIST_MAX;i++) {
    KeyState ks=keypad.key[i].kstate; if(ks!=PRESSED && ks!=HOLD) continue;
    char k=keypad.key[i].kchar;
    if(k!='X'&&k!='x'&&k!='Y'&&k!='y'&&k!='Z'&&k!='z') continue;
    anyJogKeyDown=true; if(fnHeld) continue;
    switch(k) { case 'X':jx++;downXp=true;break; case 'x':jx--;downXn=true;break; case 'Y':jy++;break; case 'y':jy--;break; case 'Z':jz++;downZp=true;break; case 'z':jz--;downZn=true;break; }
  }
  if(jogRequireRelease) { if(!anyJogKeyDown) jogRequireRelease=false; else { jx=jy=jz=0; downXp=downXn=downZp=downZn=false; } }
  float jlen=sqrtf(jx*jx+jy*jy+jz*jz); if(jlen>0) {jx/=jlen;jy/=jlen;jz/=jlen;}
  jogDir[0]=jx;jogDir[1]=jy;jogDir[2]=jz;

  static unsigned long homeChordMs=0,parkChordMs=0;
  static bool homeFired=false,parkFired=false;
  if(!fnHeld && downZp && downZn) { if(homeChordMs==0) homeChordMs=now; else if(!homeFired && now-homeChordMs>=CHORD_HOLD_MS) { homeFired=true; requestGoto(HOME_X,HOME_Y,HOME_Z,F("GOING HOME")); } }
  else { homeChordMs=0; homeFired=false; }
  if(!fnHeld && downXp && downXn) { if(parkChordMs==0) parkChordMs=now; else if(!parkFired && now-parkChordMs>=CHORD_HOLD_MS) { parkFired=true; requestGoto(PARK_X,PARK_Y,PARK_Z,F("GOING TO PARK")); } }
  else { parkChordMs=0; parkFired=false; }

  for (byte i = 0; i < LIST_MAX; i++) {
    char k = keypad.key[i].kchar;
    KeyState state = keypad.key[i].kstate;
    byte code = keypad.key[i].kcode;

    bool isContinuous = (k == 'X' || k == 'x' || k == 'Y' || k == 'y' || k == 'Z' || k == 'z');

    if (isContinuous) {
      if (state == IDLE || state == RELEASED) {
        keyRepeatMs[code] = 0;
      } else if ((state == PRESSED || state == HOLD) && fnHeld && manualAllowed()) {
        unsigned long repeatInterval=(k=='Z'||k=='z')?STEP_ADJUST_REPEAT_MS:MANUAL_REPEAT_MS;
        if(keyRepeatMs[code]!=0 && now-keyRepeatMs[code]<repeatInterval) continue;
        keyRepeatMs[code]=now;
        if(k=='X') adjustWrist(+1); else if(k=='x') adjustWrist(-1);
        else if(k=='Y') adjustGripper(+2); else if(k=='y') adjustGripper(-2);
        else if(k=='Z') adjustStepLevel(+1); else if(k=='z') adjustStepLevel(-1);
      }
      continue;
    }

    if (!keypad.key[i].stateChanged || state != PRESSED) continue;

    if (k == 'P') {
      if (fnHeld) {
        if(playing) lcdMessage(F("STOP PLAYBACK"),F("Then change repeat"));
        else {
          repeatMode = !repeatMode;
          lcdMessage(repeatMode ? F("REPEAT ON") : F("REPEAT OFF"), F("Playback setting"));
        }
      } else {
        togglePause();
      }
    }
    else if (k == 'S') {
      if (supervisorFaultLatched) {
        lcdMessage(F("SERVO FEEDBACK"),
                   supervisorFaultAxis == 0 ? F("AXIS A FAULT") :
                   (supervisorFaultAxis == 1 ? F("AXIS B FAULT") : F("AXIS C FAULT")));
      }
      else if (fnHeld) {
        if (!recording) {
          jogHardStop();
          if(gotoActive || gotoPending || !homed) {
            if(!gotoActive && !gotoPending && startGoto(HOME_X,HOME_Y,HOME_Z)) lcdMessage(F("HOMING..."),F("Then press REC"));
            continue;
          }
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
      } else if (supervisorFaultLatched) {
        lcdMessage(F("SERVO FEEDBACK"),
                   supervisorFaultAxis == 0 ? F("AXIS A FAULT") :
                   (supervisorFaultAxis == 1 ? F("AXIS B FAULT") : F("AXIS C FAULT")));
      } else {
        jogHardStop();
        gotoActive=false; gotoPending=false; playAfterHoming=false; playNeedsHomeAfterGoto=false;
        finalizeMovementSegment();
        finalizeWristAction();
        finalizeGripperAction();
        bool stoppingPlaybackSmoothly=requestPlaybackStop();
        if(!stoppingPlaybackSmoothly) stopPlayback();
        recording = false;
        lcdMessage(stoppingPlaybackSmoothly?F("STOPPING..."):F("STOPPED"),
                   stoppingPlaybackSmoothly?F("Decelerating"):F("Ready"));
      }
    }
  }

  recordMoveIfNeeded();
}

// -------------------- Setup / Loop --------------------
void setup() {
  pinMode(FN_LED_PIN, OUTPUT);
  digitalWrite(FN_LED_PIN, LOW);

  keypad.setDebounceTime(DEBOUNCE_MS);
  keypad.setHoldTime(MANUAL_REPEAT_MS);
  targetX=PARK_X; targetY=PARK_Y; targetZ=PARK_Z;

  // Servos remain detached at power-up. The first valid movement/action
  // attaches only the required servo group and sends its first command.
  Serial.begin(115200);
  feedbackBegin(millis());

  // After measuring the endpoint ratios, configure each axis here:
  // feedbackConfigureAxis(0, A_RATIO_AT_MIN, A_RATIO_AT_MAX, 10.0f, 170.0f);
  // feedbackConfigureAxis(1, B_RATIO_AT_MIN, B_RATIO_AT_MAX, 10.0f, 170.0f);
  // feedbackConfigureAxis(2, C_RATIO_AT_MIN, C_RATIO_AT_MAX, 10.0f, 170.0f);

  lcdInit();
  lcdMessage(F("EAZY DELTA 5AX"), F("OPEN LOOP READY"));
}

void loop() {
  feedbackUpdate(millis());
  updateSafetySupervisor();
  handleKeypad();
  updateGoto();
  updateJog();
  updatePlayback();
  updateLCD();
}
