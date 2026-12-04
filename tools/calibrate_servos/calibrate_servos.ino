/*
  Standalone Delta servo calibration utility.
  Open this sketch from tools/calibrate_servos, not from delta_openloop.
  Commands: a1500, b1500, c1500. Only the selected servo is attached.
  Start with the linkage disconnected/unloaded and use small pulse changes.
*/
#include <Servo.h>

const byte PINS[3]={3,5,6};
Servo axisServo;
char inputLine[12];
byte inputLength=0;
char activeAxis='?';
int lastPulse=1500;

void setup() {
  Serial.begin(115200);
  Serial.println(F("Delta calibration utility"));
  Serial.println(F("Commands a1500 / b1500 / c1500; one axis attached at a time."));
  Serial.println(F("Power the servo supply safely; keep the mechanism clear."));
}

void loop() {
  while (Serial.available()) {
    char ch=(char)Serial.read();
    if (ch=='\r') continue;
    if (ch=='\n') {
      inputLine[inputLength]=0;
      if (inputLength>=2) {
        char axis=inputLine[0];
        long pulse=atol(inputLine+1);
        if (axis<'a'||axis>'c'||pulse<1000||pulse>2000) {
          Serial.println(F("Use a, b or c followed by 1000..2000 us."));
        } else {
          if (activeAxis!=axis) {
            if (axisServo.attached()) axisServo.detach();
            activeAxis=axis;
            axisServo.attach(PINS[axis-'a'],1000,2000);
          }
          lastPulse=(int)pulse;
          axisServo.writeMicroseconds(lastPulse);
          Serial.print(axis); Serial.print(F(" = "));
          Serial.print(lastPulse); Serial.println(F(" us"));
        }
      }
      inputLength=0;
    } else if (inputLength<sizeof(inputLine)-1) {
      inputLine[inputLength++]=ch;
    } else {
      inputLength=0;
      Serial.println(F("Input too long; cleared."));
    }
  }
}
