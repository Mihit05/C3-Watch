#pragma once
#include <Arduino.h>

void setOledPower(bool on);
void wakeDisplay();
void updateAutoBrightness();
void goScreen(uint8_t sc);
void buttonPoll();
void drawOled();