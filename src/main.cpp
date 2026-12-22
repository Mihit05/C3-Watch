#include <Arduino.h>
#include <Wire.h>
#include "config.h"
#include "state.h"
#include "sensors.h"
#include "battery.h"
#include "ble_manager.h"
#include "ui.h"

// Global state definitions
Adafruit_SSD1306 oled(128, 64, &Wire, -1);
bool hasOled = false, hasMpu = false, hasLight = false, hasMax = false;

NimBLEServer*         server = nullptr;
NimBLECharacteristic* sensorChar = nullptr;
NimBLECharacteristic* battChar = nullptr;
volatile bool         connected = false;
volatile bool         timeSet = false;
volatile bool         useSynthetic = false;
int16_t               tzOffsetMin = 0;
String                oledText = "";
SensorPacket          last = {};
uint16_t              steps = 0;
uint16_t              synSteps = 1200;
uint8_t               beatCount = 0;

float    batV = 0;
uint8_t  batPct = 0;
bool     charging = false;

volatile uint8_t  evtType = 0;
volatile uint32_t evtStart = 0;

bool     oledAwake = true;
uint32_t lastActivity = 0;

uint8_t  gHr = 0, gSpo2 = 0, lastHr = 0, lastSpo2 = 0, avgHr = 0, avgSpo2 = 0;
uint32_t lastIr = 0, lastBeat = 0;
bool     finger = false, maxAwake = false;

void setup() {
  Serial.begin(115200);
  delay(100);
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(50000);
  Wire.setTimeOut(50);
  analogSetPinAttenuation(BAT_PIN, ADC_11db);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  lastActivity = millis();

  hasOled = probe(OLED_ADDR) && oled.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR, true, false);
  sensorsInit();

  Serial.printf("OLED:%d MPU6050:%d BH1750:%d MAX30102:%d\n", hasOled, hasMpu, hasLight, hasMax);

  bleInit();
}

void loop() {
  maxPoll();
  stepPoll();
  batRead();
  buttonPoll();
  updateAutoBrightness();

  static uint32_t lastOled = 0;
  if (micros() - lastOled >= 41667) {   // 24 FPS (~41.67 ms per frame)
    lastOled = micros();
    drawOled();
  }

  static uint32_t lastTick = 0;
  if (millis() - lastTick >= 1000) {
    lastTick = millis();
    readSensors(last);
    if (connected) {
      sensorChar->setValue((uint8_t*)&last, sizeof(last));
      sensorChar->notify();
    }
    Serial.printf("MODE=%s HR=%u(AVG=%u) SpO2=%u(AVG=%u) max=%s IR=%lu steps=%u ax=%d ay=%d az=%d lux=%u oled=%d batt=%.3fV %u%% chg=%d\n",
                  useSynthetic ? "SYN" : "REAL", lastHr, avgHr, lastSpo2, avgSpo2,
                  maxAwake ? "REC" : "SLP", lastIr, last.steps, last.ax, last.ay, last.az, last.lux,
                  oledAwake, batV, batPct, charging);
  }
  delay(2);
}