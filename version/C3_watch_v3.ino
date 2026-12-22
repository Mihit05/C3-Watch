// C3 Watch v7: 24 FPS Fluid Battery & 3D Carousel UI + MAX30102 Fixes + 5-min Duty Cycle
//              + HR/SpO2 Averages + Raise-to-Wake + Auto-Brightness + BLE Synthetic Mode
// Libraries: NimBLE-Arduino 2.x, Adafruit SSD1306 (+ Adafruit GFX)
// Works with c3-watch.html (CMD_UUID: 1=reset steps, 2=synthetic ON, 3=synthetic OFF).

#include <NimBLEDevice.h>
#include <Wire.h>
#include <Adafruit_SSD1306.h>
#include <sys/time.h>
#include <math.h>

// ---- Connect / disconnect image ----
#define U8X8_PROGMEM PROGMEM
#define IMG_X 14
#define IMG_Y 1
#define IMG_W 97
#define IMG_H 61

static const unsigned char image_RFIDDolphinReceive_bits[793] U8X8_PROGMEM = {
  0x00,0x00,0xfe,0x1f,0x00,0x00,0x00,0x01,0x00,0x00,0x00,0x00,0x00,0x00,0xc0,0x01,
  0xe0,0x01,0x00,0x80,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x30,0x00,0x00,0x06,0x00,
  0x80,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x0c,0x00,0x00,0x18,0x00,0x40,0x00,0x00,
  0x00,0x00,0x00,0x00,0x00,0x02,0x00,0x00,0x20,0x00,0x40,0x40,0x00,0x00,0xa0,0x0a,
  0x00,0x00,0x01,0x00,0x00,0x40,0x00,0x20,0x20,0x00,0x00,0xa0,0x0a,0x00,0x80,0x00,
  0x00,0x00,0x80,0x00,0x20,0x20,0x00,0x00,0xf0,0x1f,0x00,0x40,0x00,0x00,0x00,0x00,
  0x01,0x20,0x10,0x00,0x00,0x08,0x20,0x00,0x20,0x00,0x00,0x00,0x00,0x02,0x10,0x10,
  0x00,0x00,0xe4,0x4d,0x00,0x20,0x00,0x00,0x00,0x3c,0x04,0x10,0x08,0x04,0x00,0x17,
  0xcc,0x01,0x10,0x00,0x00,0x00,0x42,0x04,0x10,0x08,0x02,0x00,0x14,0x40,0x00,0x10,
  0x00,0x00,0x00,0x81,0x08,0x10,0x08,0x02,0x00,0x07,0xd0,0x01,0x08,0x06,0x00,0x80,
  0x18,0x09,0x10,0x08,0x02,0x00,0x14,0x50,0x00,0x08,0x09,0x08,0x80,0x24,0x09,0x10,
  0x08,0x02,0x00,0x07,0xd0,0x01,0x84,0x10,0x08,0x80,0x24,0x11,0x10,0x08,0x02,0x00,
  0x14,0x50,0x00,0xc4,0x10,0x10,0x80,0x24,0x11,0x10,0x08,0x04,0x00,0x17,0xd0,0x01,
  0x44,0x10,0x10,0x80,0x24,0x11,0x10,0x10,0x00,0x00,0xa4,0x4f,0x00,0x46,0x20,0x20,
  0x80,0x24,0x11,0x20,0x10,0x00,0x00,0x08,0x20,0x00,0x2a,0x20,0x20,0x80,0x24,0x11,
  0x20,0x20,0x00,0x00,0xf0,0x1f,0x00,0x36,0x20,0x40,0x80,0x18,0x11,0x20,0x20,0x00,
  0x00,0xa0,0x0a,0x00,0x1b,0xe0,0x80,0x00,0x81,0x10,0x40,0x40,0x00,0x00,0xa0,0x0a,
  0x00,0x0d,0xe0,0x00,0x01,0x42,0x10,0x40,0x00,0x00,0x00,0x00,0x00,0x00,0x07,0xe0,
  0x01,0x00,0x3c,0x18,0x80,0x00,0x00,0x00,0x00,0x00,0x00,0x03,0xf0,0x01,0x00,0x00,
  0x14,0x80,0x00,0x00,0x00,0x00,0x00,0x00,0x01,0xf0,0x03,0x00,0x00,0x0a,0x00,0x01,
  0x00,0x00,0x00,0x00,0x00,0x00,0xd0,0xff,0x01,0x00,0x08,0x00,0x00,0x00,0x00,0x00,
  0x00,0x00,0x00,0xd0,0xff,0x01,0x00,0x0c,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
  0x18,0xff,0x00,0x00,0x0e,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x08,0x3c,0x00,
  0x1f,0x0e,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x18,0x00,0x60,0x80,0x06,0x00,
  0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x0c,0x00,0x08,0x00,0x05,0x00,0x00,0x00,0x00,
  0x00,0x00,0x00,0x00,0x14,0x00,0x02,0x00,0x07,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
  0x00,0x0c,0x00,0x00,0x00,0x06,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x06,0x00,
  0x00,0x00,0x04,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x0a,0x00,0x00,0x00,0x04,
  0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x05,0x00,0x00,0x00,0x08,0x00,0x00,0x00,
  0x00,0x00,0x00,0x00,0x00,0x0b,0x00,0x00,0x00,0x08,0x00,0x00,0x00,0x00,0x00,0x00,
  0x00,0x80,0x05,0x18,0x00,0x00,0x10,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0xc0,0x02,
  0x20,0x00,0x00,0x10,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x40,0x05,0xc0,0x00,0x00,
  0x20,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0xa0,0x02,0x00,0x01,0x00,0x20,0x00,0x00,
  0x00,0x00,0x00,0x00,0x00,0x50,0x01,0x00,0x06,0x00,0x40,0x00,0x00,0x00,0x00,0x00,
  0x00,0x00,0xb0,0x00,0x14,0x08,0x00,0x40,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x58,
  0x00,0x6a,0x30,0x00,0x40,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0xac,0x00,0xd4,0x41,
  0x00,0x40,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x54,0x00,0xa8,0x83,0x01,0x40,0x00,
  0x00,0x00,0x00,0x00,0x00,0x00,0x2a,0x00,0x50,0x0f,0x02,0x40,0x00,0x00,0x00,0x00,
  0x00,0x00,0x00,0x15,0x00,0xa0,0x1e,0xfc,0x5f,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
  0x0b,0x00,0x40,0x7d,0x00,0x30,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x00,0xa0,
  0xfa,0x01,0x10,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0xf5,0x07,0x08,
  0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0xea,0xff,0x07,0x00,0x00,0x00,
  0x00,0x00,0x00,0x00,0x00,0x00,0x00,0xd0,0x5f,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
  0x00,0x00,0x00,0x00,0xa0,0x9e,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
  0x00,0x40,0x95,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x9a,
  0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x10,0x01,0x00,0x00,
  0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x08,0x01,0x00,0x00,0x00,0x00,0x00,
  0x00,0x00,0x00,0x00,0x00,0x00,0x08,0x01,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
  0x00,0x00,0x00,0x08,0x02,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
  0x08,0x02,0x00,0x00,0x00,0x00,0x00,0x00,0x00
};

// ---- Pins & I2C Addresses ----
#define SDA_PIN   6
#define SCL_PIN   7
#define OLED_ADDR 0x3C
#define MPU_ADDR  0x68
#define BH_ADDR   0x23
#define MAX_ADDR  0x57

// ---- Heart-rate & SpO2 power-saving tuning ----
#define FINGER_IR_MIN    30000     // IR below this = no finger
#define BEAT_THRESH      60.0f     // pulse swing needed to count a beat
#define MAX_LED_CUR      0x14      // ~4 mA (cooler, avoids IR=262143 saturation)
#define MAX_INTERVAL_MS  300000UL  // 5 minutes between automatic HR/SpO2 wakeups
#define MAX_MEASURE_MS   15000UL   // measure for 15 seconds each wakeup, then sleep

// ---- Button & display wake tuning ----
#define BUTTON_PIN        3        // D1 = GPIO3 (or 9 for on-board BOOT button)
#define LONG_PRESS_MS     1000
#define DEBOUNCE_MS       30
#define SCREEN_TIMEOUT_MS 30000    // OLED sleeps & returns to clock after 30 s idle
#define RAISE_AZ_THRESH   650      // milli-g facing up when looking at wrist
#define RAISE_AX_MAX      500      // roughly level left-right
#define RAISE_COOLDOWN_MS 1500

// ---- Battery (voltage divider midpoint on D0 = GPIO2) ----
#define BAT_PIN  2
#define BAT_DIV  2.0f
#define BAT_CAL  1.0f

// ---- Step counter tuning ----
#define STEP_THRESH    120.0f

#define SERVICE_UUID "7a1c0001-5b3e-4c2a-9d10-0a5e5ce1c3a0"
#define SENSOR_UUID  "7a1c0002-5b3e-4c2a-9d10-0a5e5ce1c3a0"
#define TIME_UUID    "7a1c0003-5b3e-4c2a-9d10-0a5e5ce1c3a0"
#define TEXT_UUID    "7a1c0004-5b3e-4c2a-9d10-0a5e5ce1c3a0"
#define CMD_UUID     "7a1c0005-5b3e-4c2a-9d10-0a5e5ce1c3a0"  // 1=reset steps, 2=synthetic ON, 3=synthetic OFF

struct __attribute__((packed)) SensorPacket {
  uint8_t  hr;
  uint8_t  spo2;
  int16_t  ax, ay, az;  // milli-g
  uint16_t lux;
  uint16_t steps;
  uint8_t  beat;        // increments on every detected heartbeat (wraps at 255)
};

Adafruit_SSD1306 oled(128, 64, &Wire, -1);
bool hasOled = false, hasMpu = false, hasLight = false, hasMax = false;

NimBLEServer*         server;
NimBLECharacteristic* sensorChar;
volatile bool         connected = false;
volatile bool         timeSet = false;
volatile bool         useSynthetic = false; // controlled by app (CMD_UUID: 2=ON, 3=OFF)
int16_t               tzOffsetMin = 0;
String                oledText = "";
SensorPacket          last = {};
uint16_t              steps = 0;
uint8_t               beatCount = 0;
NimBLECharacteristic* battChar = nullptr;
float                 batV = 0;
uint8_t               batPct = 0;
bool                  charging = false;
volatile uint8_t      evtType = 0;      // 0 none, 1 just connected, 2 just disconnected
volatile uint32_t     evtStart = 0;

// ---- Display wake state (raise-to-wake + button) ----
bool     oledAwake = true;
uint32_t lastActivity = 0;

// ---------- I2C helpers ----------
bool probe(uint8_t a) { Wire.beginTransmission(a); return Wire.endTransmission() == 0; }

bool readReg(uint8_t addr, uint8_t reg, uint8_t &val) {
  Wire.beginTransmission(addr); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, (uint8_t)1) != 1) return false;
  val = Wire.read();
  return true;
}

bool writeReg(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr); Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}

void setOledPower(bool on) {
  if (!hasOled || on == oledAwake) return;
  oledAwake = on;
  oled.ssd1306_command(on ? SSD1306_DISPLAYON : SSD1306_DISPLAYOFF);
}

void wakeDisplay() {
  lastActivity = millis();
  if (!oledAwake) setOledPower(true);
}

// Forward declaration for auto-brightness
bool readLux(uint16_t &lux);

// ---- Auto-Brightness (BH1750 -> SSD1306 contrast) ----
void updateAutoBrightness() {
  static uint32_t lastCheck = 0;
  static uint8_t  currentContrast = 200;
  static float    smoothLux = 100.0f;

  if (!hasOled || !hasLight || !oledAwake || millis() - lastCheck < 500) return;
  lastCheck = millis();

  uint16_t rawLux = 0;
  if (!readLux(rawLux)) return;

  smoothLux += 0.25f * ((float)rawLux - smoothLux);
  uint8_t targetContrast = (uint8_t)constrain((int)map((long)smoothLux, 0, 500, 1, 255), 1, 255);

  if (abs((int)targetContrast - (int)currentContrast) >= 6) {
    currentContrast = targetContrast;
    oled.ssd1306_command(SSD1306_SETCONTRAST);
    oled.ssd1306_command(currentContrast);
  }
}

// ---------- BLE callbacks ----------
class ServerCb : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer* s, NimBLEConnInfo& info) override {
    connected = true;
    evtType = 1; evtStart = millis();
    wakeDisplay();
  }
  void onDisconnect(NimBLEServer* s, NimBLEConnInfo& info, int reason) override {
    connected = false;
    evtType = 2; evtStart = millis();
    wakeDisplay();
    NimBLEDevice::startAdvertising();
  }
};

class TimeCb : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* c, NimBLEConnInfo& info) override {
    NimBLEAttValue v = c->getValue();
    if (v.size() < 6) return;
    const uint8_t* d = v.data();
    uint32_t epoch = d[0] | (d[1] << 8) | (d[2] << 16) | ((uint32_t)d[3] << 24);
    tzOffsetMin = (int16_t)(d[4] | (d[5] << 8));
    struct timeval tv = { (time_t)epoch, 0 };
    settimeofday(&tv, nullptr);
    timeSet = true;
  }
};

class TextCb : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* c, NimBLEConnInfo& info) override {
    NimBLEAttValue v = c->getValue();
    char buf[21] = {0};
    memcpy(buf, v.data(), min((size_t)20, (size_t)v.size()));
    oledText = String(buf);
    wakeDisplay();
  }
};

// ---------- MAX30102: heart rate + SpO2 + 5-min duty cycle + averages ----------
uint8_t  gHr = 0, gSpo2 = 0;
uint8_t  lastHr = 0, lastSpo2 = 0;   // persistent previous valid values shown on display
uint32_t hrSum = 0, hrCount = 0;
uint32_t spo2Sum = 0, spo2Count = 0;
uint8_t  avgHr = 0, avgSpo2 = 0;

uint32_t lastIr = 0;
bool     finger = false;
uint32_t fingerSince = 0, lastBeat = 0;
float    dcIr = 0, dcRed = 0, sIr = 0, sRed = 0;
bool     armed = false;
float    bpmHist[4];
int      bpmIdx = 0, bpmCount = 0;
float    accIr = 0, accRed = 0;
int      accN = 0;

bool     maxAwake = false;
uint32_t maxWindowStart = 0;

void maxSleep() {
  if (!hasMax) return;
  writeReg(MAX_ADDR, 0x09, 0x80); // hardware shutdown (~0.7 uA)
  maxAwake = false;
  finger = false;
  Serial.println("MAX30102 -> SLEEP");
}

void maxWake() {
  if (!hasMax) return;
  writeReg(MAX_ADDR, 0x04, 0);
  writeReg(MAX_ADDR, 0x05, 0);
  writeReg(MAX_ADDR, 0x06, 0);
  writeReg(MAX_ADDR, 0x09, 0x03); // SpO2 mode, SHDN = 0
  maxAwake = true;
  maxWindowStart = millis();
  Serial.println("MAX30102 -> WAKE (15s measure)");
}

bool maxInit() {
  uint8_t id = 0;
  if (!readReg(MAX_ADDR, 0xFF, id) || id != 0x15) return false;
  writeReg(MAX_ADDR, 0x09, 0x40); delay(100);        // reset
  writeReg(MAX_ADDR, 0x08, 0x1F);                    // FIFO: no averaging, rollover on
  writeReg(MAX_ADDR, 0x09, 0x03);                    // SpO2 mode (red + IR)
  writeReg(MAX_ADDR, 0x0A, 0x66);                    // 16384 nA range, 100 sps, 215 us pulse (cool & no clip)
  writeReg(MAX_ADDR, 0x0C, MAX_LED_CUR);             // red LED (~4 mA)
  writeReg(MAX_ADDR, 0x0D, MAX_LED_CUR);             // IR LED (~4 mA)
  writeReg(MAX_ADDR, 0x04, 0); writeReg(MAX_ADDR, 0x05, 0); writeReg(MAX_ADDR, 0x06, 0);
  maxAwake = true;
  maxWindowStart = millis();
  return true;
}

void resetFinger() {
  // Keep lastHr, lastSpo2, avgHr, avgSpo2 untouched so previous values remain on display
  finger = false; gHr = 0; gSpo2 = 0;
  bpmCount = 0; bpmIdx = 0; accN = 0; accIr = accRed = 0;
  armed = false; lastBeat = 0; sIr = sRed = 0;
}

void processSample(uint32_t red, uint32_t ir) {
  uint32_t now = millis();
  lastIr = ir;
  if (ir < FINGER_IR_MIN) { resetFinger(); return; }
  if (!finger) {
    resetFinger();
    finger = true; fingerSince = now;
    dcIr = ir; dcRed = red;
  }
  dcIr  += 0.01f * (ir  - dcIr);
  dcRed += 0.01f * (red - dcRed);
  sIr   += 0.25f * ((ir  - dcIr)  - sIr);
  sRed  += 0.25f * ((red - dcRed) - sRed);

  if (now - fingerSince < 3000) return;

  if (sIr < -BEAT_THRESH) armed = true;
  if (armed && sIr > 0 && now - lastBeat > 300) {
    if (lastBeat) {
      float bpm = 60000.0f / (now - lastBeat);
      if (bpm >= 40 && bpm <= 200) {
        bpmHist[bpmIdx++ % 4] = bpm;
        if (bpmCount < 4) bpmCount++;
        float sum = 0;
        for (int i = 0; i < bpmCount; i++) sum += bpmHist[i];
        gHr = (uint8_t)roundf(sum / bpmCount);
        lastHr = gHr;
        hrSum += gHr;
        hrCount++;
        avgHr = (uint8_t)roundf((float)hrSum / hrCount);
      }
    }
    lastBeat = now;
    beatCount++;
    armed = false;
  }
  if (lastBeat && now - lastBeat > 3000) gHr = 0;

  accIr += sIr * sIr; accRed += sRed * sRed; accN++;
  if (accN >= 400) {
    float rIr = sqrtf(accIr / accN), rRed = sqrtf(accRed / accN);
    if (rIr > 0 && dcIr > 0 && dcRed > 0) {
      float R = (rRed / dcRed) / (rIr / dcIr);
      int sp = (int)(110.0f - 25.0f * R);
      gSpo2 = (uint8_t)constrain(sp, 70, 100);
      lastSpo2 = gSpo2;
      spo2Sum += gSpo2;
      spo2Count++;
      avgSpo2 = (uint8_t)roundf((float)spo2Sum / spo2Count);
    }
    accN = 0; accIr = accRed = 0;
  }
}

void maxPoll() {
  if (!hasMax || useSynthetic) return;
  uint32_t now = millis();

  if (maxAwake) {
    if (now - maxWindowStart >= MAX_MEASURE_MS) {
      maxSleep();
      return;
    }
  } else {
    if (now - maxWindowStart >= MAX_INTERVAL_MS) {
      maxWake();
    } else {
      return;
    }
  }

  uint8_t wr, rd;
  if (!readReg(MAX_ADDR, 0x04, wr) || !readReg(MAX_ADDR, 0x06, rd)) return;
  int n = (wr - rd) & 0x1F;
  while (n-- > 0) {
    Wire.beginTransmission(MAX_ADDR); Wire.write(0x07);
    if (Wire.endTransmission(false) != 0) return;
    if (Wire.requestFrom((uint8_t)MAX_ADDR, (uint8_t)6) != 6) return;
    uint8_t b[6];
    for (int i = 0; i < 6; i++) b[i] = Wire.read();
    uint32_t red = (((uint32_t)b[0] << 16) | ((uint32_t)b[1] << 8) | b[2]) & 0x3FFFF;
    uint32_t ir  = (((uint32_t)b[3] << 16) | ((uint32_t)b[4] << 8) | b[5]) & 0x3FFFF;
    processSample(red, ir);
  }
}

// ---------- Synthetic Data Generator (only active when app enables it) ----------
uint32_t synLastUpdate = 0;
uint8_t  synHr = 74, synSpo2 = 98;
uint16_t synSteps = 1200;

void updateSynthetic(SensorPacket &p) {
  uint32_t now = millis();
  if (now - synLastUpdate >= 1000) {
    synLastUpdate = now;
    synHr = (uint8_t)constrain((int)synHr + random(-2, 3), 68, 92);
    if (random(0, 4) == 0) {
      synSpo2 = (uint8_t)constrain((int)synSpo2 + random(-1, 2), 96, 99);
    }
    // Steps intentionally NOT faked here
    beatCount++;

    lastHr = synHr;
    lastSpo2 = synSpo2;
    hrSum += synHr; hrCount++;
    avgHr = (uint8_t)roundf((float)hrSum / hrCount);
    spo2Sum += synSpo2; spo2Count++;
    avgSpo2 = (uint8_t)roundf((float)spo2Sum / spo2Count);
    lastBeat = now;
  }
  p.hr    = synHr;
  p.spo2  = synSpo2;
  p.ax    = (int16_t)random(-150, 151);
  p.ay    = (int16_t)random(-150, 151);
  p.az    = (int16_t)(950 + random(-80, 81));
  p.lux   = (uint16_t)random(180, 420);
  p.steps = steps; // Always send real MPU6050 steps
  p.beat  = beatCount;
}

// ---------- MPU6050 and BH1750 ----------
bool readMpu(int16_t &ax, int16_t &ay, int16_t &az) {
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)6) != 6) return false;
  int16_t x = (Wire.read() << 8) | Wire.read();
  int16_t y = (Wire.read() << 8) | Wire.read();
  int16_t z = (Wire.read() << 8) | Wire.read();
  ax = (int16_t)(x * 1000L / 8192);
  ay = (int16_t)(y * 1000L / 8192);
  az = (int16_t)(z * 1000L / 8192);
  return true;
}

bool readLux(uint16_t &lux) {
  if (Wire.requestFrom((uint8_t)BH_ADDR, (uint8_t)2) != 2) return false;
  uint16_t raw = (Wire.read() << 8) | Wire.read();
  float lx = raw / 1.2f;
  lux = (uint16_t)(lx > 65535 ? 65535 : lx);
  return true;
}

void readSensors(SensorPacket &p) {
  if (useSynthetic) {
    updateSynthetic(p);
    return;
  }
  p.hr = lastHr;
  p.spo2 = lastSpo2;
  p.steps = steps;
  p.beat = beatCount;
  int16_t ax, ay, az;
  uint16_t lux;
  if (hasMpu && readMpu(ax, ay, az)) { p.ax = ax; p.ay = ay; p.az = az; }
  if (hasLight && readLux(lux)) p.lux = lux;
}

// ---------- Step counter + Raise-to-Wake (runs at ~50 Hz) ----------
float    stepLp = 1000, stepAvg = 1000;
uint32_t lastStep = 0;
bool     stepArmed = true;
bool     wristWasDown = true;
uint32_t lastRaiseWake = 0;

void stepPoll() {
  static uint32_t t = 0;
  if (!hasMpu || millis() - t < 20) return;
  t = millis();
  int16_t ax, ay, az;
  if (!readMpu(ax, ay, az)) return;

  // Raise-to-wake detection assuming watch is worn on the wrist
  bool lookingAtWrist = (az > RAISE_AZ_THRESH) && (abs(ax) < RAISE_AX_MAX);
  bool loweredWrist   = (az < 350) || (abs(ax) > 750);
  if (loweredWrist) {
    wristWasDown = true;
  } else if (wristWasDown && lookingAtWrist && (t - lastRaiseWake > RAISE_COOLDOWN_MS)) {
    wristWasDown = false;
    lastRaiseWake = t;
    wakeDisplay();
  }

  float m = sqrtf((float)ax * ax + (float)ay * ay + (float)az * az);
  stepLp  += 0.4f  * (m - stepLp);
  stepAvg += 0.02f * (stepLp - stepAvg);
  float hp = stepLp - stepAvg;
  if (stepArmed && hp > STEP_THRESH && t - lastStep > 250) {
    steps++;
    lastStep = t;
    stepArmed = false;
  } else if (!stepArmed && hp < STEP_THRESH * 0.3f) {
    stepArmed = true;
  }
}

class CmdCb : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* c, NimBLEConnInfo& info) override {
    NimBLEAttValue v = c->getValue();
    if (v.size() < 1) return;
    uint8_t cmd = v.data()[0];
    if (cmd == 1) {
      steps = 0;
      synSteps = 0;
    } else if (cmd == 2) {
      useSynthetic = true;
      Serial.println("MODE -> SYNTHETIC DATA");
    } else if (cmd == 3) {
      useSynthetic = false;
      Serial.println("MODE -> REAL SENSORS");
    }
  }
};

// ---------- Battery ----------
static const float   BAT_V[] = {4.20, 4.15, 4.11, 4.08, 4.02, 3.98, 3.95, 3.91, 3.87, 3.85, 3.84, 3.82, 3.80, 3.79, 3.77, 3.75, 3.73, 3.71, 3.69, 3.61, 3.27};
static const uint8_t BAT_P[] = { 100,   95,   90,   85,   80,   75,   70,   65,   60,   55,   50,   45,   40,   35,   30,   25,   20,   15,   10,    5,    0};

uint8_t voltsToPercent(float v) {
  const int n = sizeof(BAT_V) / sizeof(BAT_V[0]);
  if (v >= BAT_V[0]) return 100;
  if (v <= BAT_V[n - 1]) return 0;
  for (int i = 0; i < n - 1; i++) {
    if (v <= BAT_V[i] && v > BAT_V[i + 1]) {
      float f = (v - BAT_V[i + 1]) / (BAT_V[i] - BAT_V[i + 1]);
      return (uint8_t)roundf(BAT_P[i + 1] + f * (BAT_P[i] - BAT_P[i + 1]));
    }
  }
  return 0;
}

void batRead() {
  static uint32_t t = 0;
  if (t && millis() - t < 1000) return;
  t = millis();

  uint32_t sum = 0;
  for (int i = 0; i < 16; i++) sum += analogReadMilliVolts(BAT_PIN);
  float v = (sum / 16.0f) / 1000.0f * BAT_DIV * BAT_CAL;

  static float fast = 0, slow = 0;
  if (fast == 0) { fast = slow = v; batV = v; }
  fast += 0.3f  * (v - fast);
  slow += 0.02f * (v - slow);
  batV  += 0.1f * (v - batV);

  float d = fast - slow;
  if (d > 0.06f)  charging = true;
  if (d < -0.06f) charging = false;

  batPct = voltsToPercent(batV);

  static uint8_t lastSent = 255;
  if (battChar && batPct != lastSent) {
    lastSent = batPct;
    battChar->setValue(&batPct, 1);
    if (connected) battChar->notify();
  }
}

// ---------- OLED UI Sprites & Animations (24 FPS) ----------
static const uint8_t HEART_SMALL[] PROGMEM = {
  0x3C, 0x3C, 0x7E, 0x7E, 0xFF, 0xFF, 0xFF, 0xFF,
  0xFF, 0xFF, 0xFF, 0xFF, 0x7F, 0xFE, 0x7F, 0xFE,
  0x3F, 0xFC, 0x1F, 0xF8, 0x0F, 0xF0, 0x07, 0xE0,
  0x03, 0xC0, 0x01, 0x80
};

static const uint8_t HEART_BIG[] PROGMEM = {
  0x1E, 0x78, 0x00, 0x3F, 0xFC, 0x00, 0x7F, 0xFE, 0x00,
  0xFF, 0xFF, 0x00, 0xFF, 0xFF, 0x00, 0xFF, 0xFF, 0x00,
  0xFF, 0xFF, 0x00, 0x7F, 0xFE, 0x00, 0x7F, 0xFE, 0x00,
  0x3F, 0xFC, 0x00, 0x3F, 0xFC, 0x00, 0x1F, 0xF8, 0x00,
  0x0F, 0xF0, 0x00, 0x07, 0xE0, 0x00, 0x03, 0xC0, 0x00,
  0x01, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};

static const uint8_t RUNNER_FRAMES[8][40] PROGMEM = {
  { 0x01, 0xE0, 0x03, 0xF0, 0x03, 0xF0, 0x01, 0xE0, 0x00, 0xC0,
    0x07, 0xF8, 0x0C, 0xCC, 0x18, 0xC6, 0x30, 0xC0, 0x00, 0xC0,
    0x01, 0x80, 0x01, 0x80, 0x03, 0xC0, 0x06, 0x70, 0x0C, 0x18,
    0x18, 0x18, 0x30, 0x30, 0x60, 0x00, 0xC0, 0x00, 0x00, 0x00 },
  { 0x01, 0xE0, 0x03, 0xF0, 0x03, 0xF0, 0x01, 0xE0, 0x00, 0xC0,
    0x03, 0xF0, 0x06, 0xD8, 0x04, 0xC8, 0x00, 0xC0, 0x01, 0x80,
    0x01, 0x80, 0x03, 0xC0, 0x06, 0x60, 0x0C, 0x30, 0x06, 0x30,
    0x03, 0x30, 0x00, 0x60, 0x00, 0xC0, 0x00, 0x00, 0x00, 0x00 },
  { 0x01, 0xE0, 0x03, 0xF0, 0x03, 0xF0, 0x01, 0xE0, 0x00, 0xC0,
    0x07, 0xF8, 0x0C, 0xCC, 0x18, 0xC6, 0x30, 0xC0, 0x00, 0xC0,
    0x01, 0x80, 0x01, 0x80, 0x03, 0xC0, 0x06, 0xE0, 0x0C, 0x70,
    0x18, 0x38, 0x30, 0x1C, 0x60, 0x0E, 0xC0, 0x00, 0x00, 0x00 },
  { 0x01, 0xE0, 0x03, 0xF0, 0x03, 0xF0, 0x01, 0xE0, 0x00, 0xC0,
    0x03, 0xF0, 0x06, 0xD8, 0x00, 0xC0, 0x00, 0xC0, 0x01, 0x80,
    0x01, 0x80, 0x03, 0xC0, 0x07, 0x80, 0x0D, 0x80, 0x19, 0x80,
    0x01, 0x80, 0x01, 0x80, 0x01, 0xC0, 0x00, 0x00, 0x00, 0x00 },
  { 0x00, 0xF0, 0x01, 0xF8, 0x01, 0xF8, 0x00, 0xF0, 0x00, 0xC0,
    0x0F, 0xFC, 0x18, 0xC6, 0x30, 0xC2, 0x00, 0xC0, 0x01, 0x80,
    0x01, 0x80, 0x03, 0xC0, 0x06, 0x60, 0x0C, 0x30, 0x18, 0x18,
    0x30, 0x0C, 0x60, 0x06, 0xC0, 0x03, 0x00, 0x00, 0x00, 0x00 },
  { 0x00, 0xF0, 0x01, 0xF8, 0x01, 0xF8, 0x00, 0xF0, 0x00, 0xC0,
    0x03, 0xF0, 0x06, 0xD8, 0x04, 0xC8, 0x00, 0xC0, 0x01, 0x80,
    0x01, 0x80, 0x03, 0xC0, 0x06, 0x60, 0x0C, 0x30, 0x06, 0x30,
    0x03, 0x30, 0x00, 0x60, 0x00, 0xC0, 0x00, 0x00, 0x00, 0x00 },
  { 0x00, 0xF0, 0x01, 0xF8, 0x01, 0xF8, 0x00, 0xF0, 0x00, 0xC0,
    0x0F, 0xFC, 0x18, 0xC6, 0x30, 0xC2, 0x00, 0xC0, 0x01, 0x80,
    0x01, 0x80, 0x03, 0xC0, 0x07, 0x80, 0x0D, 0x80, 0x19, 0x80,
    0x01, 0x80, 0x01, 0x80, 0x01, 0xC0, 0x00, 0x00, 0x00, 0x00 },
  { 0x00, 0xF0, 0x01, 0xF8, 0x01, 0xF8, 0x00, 0xF0, 0x00, 0xC0,
    0x03, 0xF0, 0x06, 0xD8, 0x00, 0xC0, 0x00, 0xC0, 0x01, 0x80,
    0x01, 0x80, 0x03, 0xC0, 0x07, 0x80, 0x0D, 0x80, 0x19, 0x80,
    0x01, 0x80, 0x01, 0x80, 0x01, 0xC0, 0x00, 0x00, 0x00, 0x00 }
};

static const uint8_t ICON_O2[] PROGMEM = {
  0x1F, 0xF8, 0x00, 0x3F, 0xFC, 0x00, 0x7F, 0xFE, 0x00,
  0xF0, 0x0F, 0x00, 0xE0, 0x07, 0x00, 0xE0, 0x07, 0x00,
  0xE0, 0x07, 0x00, 0xE0, 0x07, 0x00, 0xE0, 0x07, 0x00,
  0xE0, 0x07, 0x00, 0xE0, 0x07, 0x00, 0xE0, 0x07, 0x00,
  0xE0, 0x07, 0x80, 0xF0, 0x0F, 0x40, 0x7F, 0xFE, 0x40,
  0x3F, 0xFC, 0x40, 0x1F, 0xFB, 0x80, 0x00, 0x04, 0x00,
  0x00, 0x04, 0x00, 0x00, 0x04, 0x00, 0x00, 0x03, 0xC0
};

static const uint8_t BEAT_TIMELINE[24] = {
  1, 1, 1, 0, 0, 1, 1, 0,
  0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
};

// ---------- Screens + button ----------
enum Screen : uint8_t { SCR_HOME, SCR_HEART, SCR_STEPS, SCR_SPO2, SCR_BATT, SCR_COUNT };
uint8_t  screen = SCR_HOME;
uint32_t screenSince = 0;

float    carouselAngle = 0.0f;
float    targetAngle   = 0.0f;
uint16_t uiTick        = 0;

void goScreen(uint8_t sc) {
  uint8_t prev = screen;
  screen = sc;
  screenSince = millis();
  evtType = 0;
  wakeDisplay();

  if (sc == SCR_HEART) {
    if (prev == SCR_HOME) {
      carouselAngle = 0.0f;
      targetAngle   = 0.0f;
    } else {
      targetAngle -= (2.0f * PI) / 3.0f;
    }
  } else if (sc == SCR_STEPS) {
    targetAngle = -(2.0f * PI) / 3.0f;
  } else if (sc == SCR_SPO2) {
    targetAngle = -(4.0f * PI) / 3.0f;
  }
}

void buttonPoll() {
  static bool lastRaw = HIGH, stable = HIGH, longDone = false;
  static uint32_t lastChange = 0, pressedAt = 0;
  uint32_t now = millis();
  bool raw = digitalRead(BUTTON_PIN);
  if (raw != lastRaw) { lastRaw = raw; lastChange = now; }
  if (raw != stable && now - lastChange >= DEBOUNCE_MS) {
    stable = raw;
    if (stable == LOW) {
      pressedAt = now;
      longDone = false;
      if (!oledAwake) { wakeDisplay(); longDone = true; } // first tap wakes screen without skipping
    } else if (!longDone) {
      goScreen((screen + 1) % SCR_COUNT);
    }
  }
  if (stable == LOW && !longDone && now - pressedAt >= LONG_PRESS_MS) {
    longDone = true;
    goScreen(SCR_HOME);
  }
  // Re-read millis() to avoid unsigned underflow after goScreen()
  uint32_t now2 = millis();
  if (SCREEN_TIMEOUT_MS && screen != SCR_HOME && now2 - screenSince > SCREEN_TIMEOUT_MS) {
    goScreen(SCR_HOME);
  }
  if (SCREEN_TIMEOUT_MS && oledAwake && (now2 - lastActivity > SCREEN_TIMEOUT_MS)) {
    setOledPower(false);
  }
}

// ---------- Drawing helpers ----------
void centerText(const char* str, int y, int size) {
  int16_t x1, y1; uint16_t w, h;
  oled.setTextSize(size);
  oled.getTextBounds(str, 0, y, &x1, &y1, &w, &h);
  oled.setCursor((128 - (int)w) / 2, y);
  oled.print(str);
}

void drawScaledBitmap(int cx, int cy, const uint8_t* bitmap, uint8_t w, uint8_t h, float scale) {
  int nw = max(4, (int)roundf(w * scale));
  int nh = max(4, (int)roundf(h * scale));
  int x0 = cx - nw / 2;
  int y0 = cy - nh / 2;
  uint8_t byteWidth = (w + 7) / 8;

  for (int dy = 0; dy < nh; dy++) {
    int sy = (dy * h) / nh;
    for (int dx = 0; dx < nw; dx++) {
      int sx = (dx * w) / nw;
      uint8_t b = pgm_read_byte(bitmap + sy * byteWidth + (sx / 8));
      if (b & (0x80 >> (sx & 7))) {
        oled.drawPixel(x0 + dx, y0 + dy, SSD1306_WHITE);
      }
    }
  }
}

void drawFluidBattery(uint8_t pct, bool isChg, uint16_t tick) {
  pct = constrain(pct, 0, 100);
  oled.fillRect(3, 0, 5, 2, SSD1306_WHITE);
  oled.drawRect(0, 2, 11, 62, SSD1306_WHITE);

  const int cavityTop = 4;
  const int cavityBot = 61;
  const int cavityH   = cavityBot - cavityTop + 1;
  int fillH = (int)roundf((pct / 100.0f) * cavityH);
  int baseSurfaceY = cavityBot - fillH + 1;

  float speed = isChg ? 0.65f : 0.35f;
  float phase = tick * speed;
  for (int x = 2; x <= 8; x++) {
    float wave = (pct > 3 && pct < 98) ? sinf(phase + (x - 2) * 0.85f) * 1.1f : 0.0f;
    int surfY = constrain((int)roundf(baseSurfaceY + wave), cavityTop, cavityBot + 1);
    if (surfY <= cavityBot) {
      oled.drawFastVLine(x, surfY, cavityBot - surfY + 1, SSD1306_WHITE);
    }
  }

  if (fillH > 8) {
    int span = fillH - 4;
    int b1 = cavityBot - 2 - (tick % span);
    int b2 = cavityBot - 2 - ((tick + 17) % span);
    int b3 = cavityBot - 2 - ((tick * 2 + 9) % span);
    if (b1 > baseSurfaceY + 3) oled.drawPixel(4, b1, SSD1306_BLACK);
    if (b2 > baseSurfaceY + 3) oled.drawPixel(6, b2, SSD1306_BLACK);
    if (b3 > baseSurfaceY + 3) oled.drawPixel(3, b3, SSD1306_BLACK);
  }
}

void drawCarouselView(uint8_t activeMode) {
  carouselAngle += (targetAngle - carouselAngle) * 0.30f;
  if (fabsf(targetAngle - carouselAngle) < 0.02f) carouselAngle = targetAngle;
  bool isSettled = fabsf(targetAngle - carouselAngle) < 0.04f;

  // Diamond perspective borders
  oled.drawLine(0, 18, 64, 0, SSD1306_WHITE);
  oled.drawLine(64, 0, 127, 18, SSD1306_WHITE);
  oled.drawLine(0, 45, 64, 63, SSD1306_WHITE);
  oled.drawLine(64, 63, 127, 45, SSD1306_WHITE);

  // Small mode badge in top corner
  oled.setTextSize(1);

  float zDepth[3];
  uint8_t order[3] = { 0, 1, 2 };
  for (uint8_t i = 0; i < 3; i++) {
    zDepth[i] = cosf(carouselAngle + i * (2.0f * PI / 3.0f));
  }
  for (uint8_t i = 0; i < 2; i++) {
    for (uint8_t j = i + 1; j < 3; j++) {
      if (zDepth[order[i]] > zDepth[order[j]]) {
        uint8_t tmp = order[i];
        order[i] = order[j];
        order[j] = tmp;
      }
    }
  }

  for (uint8_t k = 0; k < 3; k++) {
    uint8_t idx = order[k];
    float theta = carouselAngle + idx * (2.0f * PI / 3.0f);
    float z = cosf(theta);
    int cx = (int)roundf(64.0f + 50.0f * sinf(theta));
    int cy = (int)roundf(27.0f - 2.0f * z);
    float scale = 0.65f + 0.35f * ((z + 1.0f) / 2.0f);

    if (idx == 0) {
      bool sensorPulse = (lastBeat && (millis() - lastBeat < 180));
      bool demoPulse   = (!lastHr && BEAT_TIMELINE[uiTick % 24] == 1);
      bool beatBig     = (activeMode == 0 && isSettled && (sensorPulse || demoPulse));
      if (beatBig) {
        drawScaledBitmap(cx, cy, HEART_BIG, 20, 18, scale);
      } else {
        drawScaledBitmap(cx, cy, HEART_SMALL, 16, 14, scale);
      }
    } else if (idx == 1) {
      uint8_t walkPose = (activeMode == 1) ? (uiTick % 8) : 0;
      drawScaledBitmap(cx, cy, RUNNER_FRAMES[walkPose], 16, 20, scale);
    } else {
      float o2Pulse = (activeMode == 2 && isSettled && (uiTick % 24) < 8) ? 1.08f : 1.0f;
      drawScaledBitmap(cx, cy, ICON_O2, 18, 21, scale * o2Pulse);
    }
  }

  // Metric readout + AVG directly below the centered active icon
  if (isSettled) {
    char buf[24];
    if (activeMode == 0) {
      if (lastHr > 0) {
        snprintf(buf, sizeof buf, "%u BPM", (unsigned)lastHr);
        centerText(buf, 41, 1);
        snprintf(buf, sizeof buf, "AVG %u", (unsigned)avgHr);
        centerText(buf, 50, 1);
      } else if (maxAwake && finger) {
        centerText("Measuring...", 43, 1);
      } else {
        centerText("Place finger", 43, 1);
      }
    } else if (activeMode == 1) {
      snprintf(buf, sizeof buf, "%u STP", (unsigned)(useSynthetic ? synSteps : steps));
      centerText(buf, 43, 1);
    } else {
      if (lastSpo2 > 0) {
        snprintf(buf, sizeof buf, "SpO2 %u%%", (unsigned)lastSpo2);
        centerText(buf, 41, 1);
        snprintf(buf, sizeof buf, "AVG %u%%", (unsigned)avgSpo2);
        centerText(buf, 50, 1);
      } else if (maxAwake && finger) {
        centerText("Measuring...", 43, 1);
      } else {
        centerText("Place finger", 43, 1);
      }
    }
  }
}

void drawHeader(const char* title) {
  char pg[10];
  snprintf(pg, sizeof pg, "%s%u/%u", useSynthetic ? "SYN " : "", (unsigned)screen, (unsigned)(SCR_COUNT - 1));
  oled.setTextSize(1);
  oled.setCursor(0, 0);
  oled.print(title);
  oled.setCursor(128 - 6 * (int)strlen(pg), 0);
  oled.print(pg);
  oled.drawFastHLine(0, 10, 128, SSD1306_WHITE);
}

void drawHint() {
  oled.setTextSize(1);
  oled.setCursor(0, 56);
  oled.print("press=next hold=home");
}

void drawOled() {
  if (!hasOled || !oledAwake) return;
  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);

  if (evtType) {
    uint32_t el = millis() - evtStart;
    if (el < 2000) {
      oled.drawXBitmap(IMG_X, IMG_Y, image_RFIDDolphinReceive_bits, IMG_W, IMG_H, SSD1306_WHITE);
      oled.display();
      return;
    }
    if (el < 3500) {
      oled.setTextSize(2);
      oled.setCursor(10, 12);
      oled.print("Bluetooth");
      oled.setCursor(evtType == 1 ? 10 : 40, 36);
      oled.print(evtType == 1 ? "connected" : "lost");
      oled.display();
      return;
    }
    evtType = 0;
  }

  char buf[24];
  switch (screen) {
    case SCR_HEART: {
      drawCarouselView(0);
      break;
    }
    case SCR_STEPS: {
      drawCarouselView(1);
      break;
    }
    case SCR_SPO2: {
      drawCarouselView(2);
      break;
    }
    case SCR_BATT: {
      drawHeader("BATTERY");
      oled.drawRect(6, 20, 44, 22, SSD1306_WHITE);
      oled.fillRect(50, 26, 3, 10, SSD1306_WHITE);
      oled.fillRect(8, 22, (batPct * 40) / 100, 18, SSD1306_WHITE);
      snprintf(buf, sizeof buf, "%u%%", (unsigned)batPct);
      oled.setTextSize(2);
      oled.setCursor(62, 20);
      oled.print(buf);
      snprintf(buf, sizeof buf, "%.2fV", batV);
      oled.setTextSize(1);
      oled.setCursor(62, 40);
      oled.print(buf);
      oled.setCursor(6, 47);
      oled.print(charging ? "Charging" : "On battery");
      drawHint();
      break;
    }
    default: {   // SCR_HOME: Fluid battery on left + Clock & Date
      drawFluidBattery(batPct, charging, uiTick);

      oled.drawFastHLine(32, 16, 34, SSD1306_WHITE);
      oled.drawFastHLine(72, 16, 34, SSD1306_WHITE);
      oled.drawFastVLine(32, 16, 3, SSD1306_WHITE);
      oled.drawFastVLine(105, 16, 3, SSD1306_WHITE);
      oled.drawFastHLine(32, 58, 74, SSD1306_WHITE);
      oled.drawFastVLine(32, 56, 3, SSD1306_WHITE);
      oled.drawFastVLine(105, 56, 3, SSD1306_WHITE);

      oled.setTextSize(1);
      oled.setCursor(108, 0);
      oled.print(connected ? "BLE" : "...");
      if (useSynthetic) {
        oled.setCursor(16, 0);
        oled.print("SYN");
      }

      if (timeSet) {
        time_t now = time(nullptr) + tzOffsetMin * 60;
        struct tm t;
        gmtime_r(&now, &t);

        char hhStr[4], mmStr[4];
        snprintf(hhStr, sizeof hhStr, "%02d", t.tm_hour);
        snprintf(mmStr, sizeof mmStr, "%02d", t.tm_min);

        oled.setTextSize(2);
        oled.setCursor(33, 23);
        oled.print(hhStr);
        if ((uiTick % 24) < 18) {
          oled.fillRect(61, 27, 3, 3, SSD1306_WHITE);
          oled.fillRect(61, 37, 3, 3, SSD1306_WHITE);
        }
        oled.setCursor(70, 23);
        oled.print(mmStr);

        strftime(buf, sizeof buf, "%a, %d %b", &t);
        oled.setTextSize(1);
        oled.setCursor(37, 46);
        oled.print(buf);
      } else {
        oled.setTextSize(2);
        oled.setCursor(33, 23);
        oled.print("--");
        if ((uiTick % 24) < 18) {
          oled.fillRect(61, 27, 3, 3, SSD1306_WHITE);
          oled.fillRect(61, 37, 3, 3, SSD1306_WHITE);
        }
        oled.setCursor(70, 23);
        oled.print("--");

        oled.setTextSize(1);
        oled.setCursor(37, 46);
        oled.print("Sync BLE...");
      }

      if (oledText.length() > 0) {
        oled.setTextSize(1);
        oled.setCursor(16, 6);
        oled.print(oledText);
      }
      break;
    }
  }
  oled.display();
  uiTick++;
}

// ---------- setup / loop ----------
void setup() {
  Serial.begin(115200);
  delay(100);
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(50000);   // 50 kHz for stable MAX30102 comms on mixed 1.8V/3.3V pull-ups
  Wire.setTimeOut(50);
  analogSetPinAttenuation(BAT_PIN, ADC_11db);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  lastActivity = millis();

  hasOled = probe(OLED_ADDR) && oled.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR, true, false);
  if (probe(MPU_ADDR)) {
    writeReg(MPU_ADDR, 0x6B, 0x00);
    writeReg(MPU_ADDR, 0x1C, 0x08);
    hasMpu = true;
  }
  if (probe(BH_ADDR)) {
    Wire.beginTransmission(BH_ADDR); Wire.write(0x01); Wire.endTransmission();
    Wire.beginTransmission(BH_ADDR); Wire.write(0x10); Wire.endTransmission();
    hasLight = true;
  }

  for (int attempt = 0; attempt < 5; attempt++) {
    if (probe(MAX_ADDR) && maxInit()) {
      hasMax = true;
      break;
    }
    delay(100);
  }
  Serial.printf("OLED:%d MPU6050:%d BH1750:%d MAX30102:%d\n", hasOled, hasMpu, hasLight, hasMax);

  NimBLEDevice::init("C3Watch");
  NimBLEDevice::setMTU(64);
  server = NimBLEDevice::createServer();
  server->setCallbacks(new ServerCb());

  NimBLEService* svc = server->createService(SERVICE_UUID);
  sensorChar = svc->createCharacteristic(SENSOR_UUID, NIMBLE_PROPERTY::NOTIFY);
  svc->createCharacteristic(TIME_UUID, NIMBLE_PROPERTY::WRITE)->setCallbacks(new TimeCb());
  svc->createCharacteristic(TEXT_UUID, NIMBLE_PROPERTY::WRITE)->setCallbacks(new TextCb());
  svc->createCharacteristic(CMD_UUID, NIMBLE_PROPERTY::WRITE)->setCallbacks(new CmdCb());
  svc->start();

  NimBLEService* bs = server->createService("180F");
  battChar = bs->createCharacteristic("2A19", NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);
  uint8_t level = 100;
  battChar->setValue(&level, 1);
  bs->start();

  NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
  adv->setName("C3Watch");
  adv->addServiceUUID(SERVICE_UUID);
  adv->enableScanResponse(true);
  adv->start();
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