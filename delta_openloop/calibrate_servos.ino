/*
  Delta servo pulse calibration (A=D3, B=D5, C=D6).  Serial Monitor: 115200 baud, "Newline".

  Commands:   a1500   -> servo A to 1500 us      b1480  c1520
              *1500   -> all three at once

  PROCEDURE (do this for each servo, with the arms free to move, platform removed or supported):
   1. Find the pulse where the UPPER ARM IS EXACTLY HORIZONTAL.      -> that is US90
   2. Find the pulse where the upper arm is 45 degrees BELOW horizontal (use a protractor
      or a printed 45-degree wedge).                                  -> call it US45
   3. US_PER_DEG = (US90 - US45) / 45        (the sign comes out right by itself)
   4. Put US90 and US_PER_DEG for A, B, C into config.h (SERVO_US90[], SERVO_US_PER_DEG[]).
  Keep every value between 500 and 2500 and stop before the arm hits anything.
*/
#include <Servo.h>

const byte PINS[3] = {3, 5, 6};
Servo s[3];

void setup() {
  Serial.begin(115200);
  for (byte i = 0; i < 3; i++) {
    s[i].attach(PINS[i], 500, 2500);
    s[i].writeMicroseconds(1500);
  }
  Serial.println(F("Ready. Example: a1500  or  *1500"));
}

void loop() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() < 2) return;
  char who = line[0];
  int us = constrain(line.substring(1).toInt(), 500, 2500);
  if (who == '*') {
    for (byte i = 0; i < 3; i++) s[i].writeMicroseconds(us);
  } else if (who >= 'a' && who <= 'c') {
    s[who - 'a'].writeMicroseconds(us);
  } else {
    Serial.println(F("Use a, b, c or *"));
    return;
  }
  Serial.print(who); Serial.print(F(" = ")); Serial.print(us); Serial.println(F(" us"));
}
