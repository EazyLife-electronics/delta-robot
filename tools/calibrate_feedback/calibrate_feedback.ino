/*
  EAZY LIFE Delta Robot - MG996R feedback calibration / inspection
  Arduino Nano (ATmega328P)

  Feedback taps (do not disconnect or modify the servo's internal pot):
    Axis A: wiper A0, pot reference A1
    Axis B: wiper A2, pot reference A3
    Axis C: wiper A4, pot reference A5

  This utility ONLY reads feedback. It does not drive servo signal pins.
  Keep the LCD disabled while using A4/A5 for Axis C feedback.
  Servo supply ground and Nano ground must be common.
  Use high-impedance taps; never feed a voltage above the Nano's 5V rail.

  Open Serial Monitor at 115200 baud. Move one servo slowly through its
  intended safe mechanical range and record the ratio for each endpoint.
  Ratio = wiper ADC / reference ADC, so supply-voltage changes largely cancel.
*/

#include <Arduino.h>

const byte FEEDBACK_WIPER_PIN[3] = {A0, A2, A4};
const byte FEEDBACK_REF_PIN[3]   = {A1, A3, A5};
const char AXIS_NAME[3] = {'A', 'B', 'C'};

const unsigned long SAMPLE_INTERVAL_MS = 10;   // 100 Hz
const unsigned long REPORT_INTERVAL_MS = 200;  // 5 reports/sec
const byte ADC_SAMPLES = 8;
const float FILTER_ALPHA = 0.25f;

struct AxisFeedback {
  float ratio;
  float filteredRatio;
  int wiperRaw;
  int referenceRaw;
  bool initialized;
};

AxisFeedback feedback[3];
unsigned long lastSampleMs = 0;
unsigned long lastReportMs = 0;

int readAverage(byte pin) {
  unsigned long total = 0;
  for (byte i = 0; i < ADC_SAMPLES; i++) {
    total += analogRead(pin);
  }
  return (int)(total / ADC_SAMPLES);
}

void sampleFeedback() {
  for (byte i = 0; i < 3; i++) {
    int wiper = readAverage(FEEDBACK_WIPER_PIN[i]);
    int reference = readAverage(FEEDBACK_REF_PIN[i]);

    feedback[i].wiperRaw = wiper;
    feedback[i].referenceRaw = reference;

    if (reference > 20) {
      feedback[i].ratio = (float)wiper / (float)reference;
      if (!feedback[i].initialized) {
        feedback[i].filteredRatio = feedback[i].ratio;
        feedback[i].initialized = true;
      } else {
        feedback[i].filteredRatio += FILTER_ALPHA *
          (feedback[i].ratio - feedback[i].filteredRatio);
      }
    }
  }
}

void reportFeedback() {
  Serial.println(F("Axis  Wiper  Ref    Ratio    Filtered  Status"));
  for (byte i = 0; i < 3; i++) {
    Serial.print(AXIS_NAME[i]);
    Serial.print(F("     "));
    Serial.print(feedback[i].wiperRaw);
    Serial.print(F("    "));
    Serial.print(feedback[i].referenceRaw);
    Serial.print(F("    "));

    if (feedback[i].referenceRaw <= 20 || !feedback[i].initialized) {
      Serial.println(F("--       --        CHECK REF"));
    } else {
      Serial.print(feedback[i].ratio, 4);
      Serial.print(F("   "));
      Serial.print(feedback[i].filteredRatio, 4);
      Serial.print(F("    "));
      if (feedback[i].wiperRaw < 5 ||
          feedback[i].wiperRaw > 1018 ||
          feedback[i].ratio < 0.01f ||
          feedback[i].ratio > 0.99f) {
        Serial.println(F("CHECK WIRING/RANGE"));
      } else {
        Serial.println(F("OK"));
      }
    }
  }
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  analogReference(DEFAULT);

  Serial.println(F("\nEAZY LIFE - Delta MG996R feedback calibration"));
  Serial.println(F("Read-only tool: no servo outputs are driven."));
  Serial.println(F("A: wiper A0 / ref A1 | B: A2 / A3 | C: A4 / A5"));
  Serial.println(F("Move only one axis at a time, slowly and within safe limits."));
  Serial.println(F("Record filtered ratio at both safe endpoints and at center."));
  Serial.println();
}

void loop() {
  unsigned long now = millis();

  if (now - lastSampleMs >= SAMPLE_INTERVAL_MS) {
    lastSampleMs = now;
    sampleFeedback();
  }

  if (now - lastReportMs >= REPORT_INTERVAL_MS) {
    lastReportMs = now;
    reportFeedback();
  }
}
