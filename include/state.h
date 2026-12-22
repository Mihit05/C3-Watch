#pragma once
#include <Arduino.h>
#include <Adafruit_SSD1306.h>
#include <NimBLEDevice.h>
#include "config.h"

extern Adafruit_SSD1306 oled;
extern bool hasOled, hasMpu, hasLight, hasMax;

extern NimBLEServer*         server;
extern NimBLECharacteristic* sensorChar;
extern NimBLECharacteristic* battChar;
extern volatile bool         connected;
extern volatile bool         timeSet;
extern volatile bool         useSynthetic;
extern int16_t               tzOffsetMin;
extern String                oledText;
extern SensorPacket          last;
extern uint16_t              steps;
extern uint16_t              synSteps;
extern uint8_t               beatCount;

extern float    batV;
extern uint8_t  batPct;
extern bool     charging;

extern volatile uint8_t  evtType;
extern volatile uint32_t evtStart;

extern bool     oledAwake;
extern uint32_t lastActivity;

extern uint8_t  gHr, gSpo2, lastHr, lastSpo2, avgHr, avgSpo2;
extern uint32_t lastIr, lastBeat;
extern bool     finger, maxAwake;