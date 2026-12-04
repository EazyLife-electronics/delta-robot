#pragma once
// Light-weight LCD layer: shadow buffer, row-level diffing, 400 kHz I2C, timed pop-up messages.
// Goal: as little I2C traffic as possible, because every TWI interrupt can nudge the servo pulses.
#include <Arduino.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include "config.h"

LiquidCrystal_I2C lcd(LCD_ADDR, 16, 4);
static char lcdShown[4][17];
static unsigned long lcdMessageUntilMs = 0;

void lcdInvalidate() {
  for (byte r = 0; r < 4; r++) lcdShown[r][0] = 0;   // forces a redraw of every row
}

void lcdInit() {
  Wire.begin();
  Wire.setClock(LCD_I2C_CLOCK);
  lcd.init();
  lcd.backlight();
  lcdInvalidate();
}

void lcdMessage(const __FlashStringHelper *a, const __FlashStringHelper *b) {
  lcd.clear();
  lcd.setCursor(0, 0); lcd.print(a);
  lcd.setCursor(0, 1); lcd.print(b);
  lcdInvalidate();
  lcdMessageUntilMs = millis() + LCD_MESSAGE_MS;
}

bool lcdMessageActive() {
  return (long)(millis() - lcdMessageUntilMs) < 0;
}

// Writes the row only if its text changed. Returns true if it touched the bus.
bool lcdRow(byte row, const char *text) {
  char padded[17];
  byte n = 0;
  while (text[n] && n < 16) { padded[n] = text[n]; n++; }
  while (n < 16) padded[n++] = ' ';
  padded[16] = 0;
  if (strcmp(padded, lcdShown[row]) == 0) return false;
  lcd.setCursor(0, row);
  lcd.print(padded);
  strcpy(lcdShown[row], padded);
  return true;
}
