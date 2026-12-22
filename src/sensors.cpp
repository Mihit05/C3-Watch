#include "sensors.h"
#include "state.h"
#include "ui.h"
#include <Wire.h>
#include <math.h>

// Internal MAX30102 state
static uint32_t hrSum = 0, hrCount = 0;
static uint32_t spo2Sum = 0, spo2Count = 0;
static uint32_t fingerSince = 0;
static float    dcIr = 0, dcRed = 0, sIr = 0, sRed = 0;
static bool     armed = false;
static float    bpmHist[4];
static int      bpmIdx = 0, bpmCount = 0;
static float    accIr = 0, accRed = 0;
static int      accN = 0;
static uint32_t maxWindowStart = 0;

// Synthetic state
static uint32_t synLastUpdate = 0;
static uint8_t  synHr = 74, synSpo2 = 98;

// Step & raise-to-wake state
static float    stepLp = 1000, stepAvg = 1000;
static uint32_t lastStep = 0;
static bool     stepArmed = true;
static bool     wristWasDown = true;
static uint32_t lastRaiseWake = 0;

bool probe(uint8_t a) {
  Wire.beginTransmission(a);
  return Wire.endTransmission() == 0;
}

bool readReg(uint8_t addr, uint8_t reg, uint8_t &val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, (uint8_t)1) != 1) return false;
  val = Wire.read();
  return true;
}

bool writeReg(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

void sensorsInit() {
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
}

void maxSleep() {
  if (!hasMax) return;
  writeReg(MAX_ADDR, 0x09, 0x80);
  maxAwake = false;
  finger = false;
  Serial.println("MAX30102 -> SLEEP");
}

void maxWake() {
  if (!hasMax) return;
  writeReg(MAX_ADDR, 0x04, 0);
  writeReg(MAX_ADDR, 0x05, 0);
  writeReg(MAX_ADDR, 0x06, 0);
  writeReg(MAX_ADDR, 0x09, 0x03);
  maxAwake = true;
  maxWindowStart = millis();
  Serial.println("MAX30102 -> WAKE (15s measure)");
}

bool maxInit() {
  uint8_t id = 0;
  if (!readReg(MAX_ADDR, 0xFF, id) || id != 0x15) return false;
  writeReg(MAX_ADDR, 0x09, 0x40); delay(100);
  writeReg(MAX_ADDR, 0x08, 0x1F);
  writeReg(MAX_ADDR, 0x09, 0x03);
  writeReg(MAX_ADDR, 0x0A, 0x66);
  writeReg(MAX_ADDR, 0x0C, MAX_LED_CUR);
  writeReg(MAX_ADDR, 0x0D, MAX_LED_CUR);
  writeReg(MAX_ADDR, 0x04, 0);
  writeReg(MAX_ADDR, 0x05, 0);
  writeReg(MAX_ADDR, 0x06, 0);
  maxAwake = true;
  maxWindowStart = millis();
  return true;
}

static void resetFinger() {
  finger = false; gHr = 0; gSpo2 = 0;
  bpmCount = 0; bpmIdx = 0; accN = 0; accIr = accRed = 0;
  armed = false; lastBeat = 0; sIr = sRed = 0;
}

static void processSample(uint32_t red, uint32_t ir) {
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
    if (now - maxWindowStart >= MAX_MEASURE_MS) { maxSleep(); return; }
  } else {
    if (now - maxWindowStart >= MAX_INTERVAL_MS) { maxWake(); }
    else return;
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

static void updateSynthetic(SensorPacket &p) {
  uint32_t now = millis();
  if (now - synLastUpdate >= 1000) {
    synLastUpdate = now;
    synHr = (uint8_t)constrain((int)synHr + random(-2, 3), 68, 92);
    if (random(0, 4) == 0) {
      synSpo2 = (uint8_t)constrain((int)synSpo2 + random(-1, 2), 96, 99);
    }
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
  p.steps = steps;
  p.beat  = beatCount;
}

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
  if (useSynthetic) { updateSynthetic(p); return; }
  p.hr = lastHr;
  p.spo2 = lastSpo2;
  p.steps = steps;
  p.beat = beatCount;
  int16_t ax, ay, az;
  uint16_t lux;
  if (hasMpu && readMpu(ax, ay, az)) { p.ax = ax; p.ay = ay; p.az = az; }
  if (hasLight && readLux(lux)) p.lux = lux;
}

void stepPoll() {
  static uint32_t t = 0;
  if (!hasMpu || millis() - t < 20) return;
  t = millis();
  int16_t ax, ay, az;
  if (!readMpu(ax, ay, az)) return;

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