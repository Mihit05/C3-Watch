#include "ui.h"
#include "config.h"
#include "state.h"
#include "bitmaps.h"
#include "sensors.h"
#include <time.h>
#include <math.h>

static uint8_t  screen = SCR_HOME;
static uint32_t screenSince = 0;
static float    carouselAngle = 0.0f;
static float    targetAngle   = 0.0f;
static uint16_t uiTick        = 0;

void setOledPower(bool on) {
  if (!hasOled || on == oledAwake) return;
  oledAwake = on;
  oled.ssd1306_command(on ? SSD1306_DISPLAYON : SSD1306_DISPLAYOFF);
}

void wakeDisplay() {
  lastActivity = millis();
  if (!oledAwake) setOledPower(true);
}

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

void goScreen(uint8_t sc) {
  uint8_t prev = screen;
  screen = sc;
  screenSince = millis();
  evtType = 0;
  wakeDisplay();

  if (sc == SCR_HEART) {
    if (prev == SCR_HOME) { carouselAngle = 0.0f; targetAngle = 0.0f; }
    else { targetAngle -= (2.0f * PI) / 3.0f; }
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
      if (!oledAwake) { wakeDisplay(); longDone = true; }
    } else if (!longDone) {
      goScreen((screen + 1) % SCR_COUNT);
    }
  }
  if (stable == LOW && !longDone && now - pressedAt >= LONG_PRESS_MS) {
    longDone = true;
    goScreen(SCR_HOME);
  }
  uint32_t now2 = millis();
  if (SCREEN_TIMEOUT_MS && screen != SCR_HOME && now2 - screenSince > SCREEN_TIMEOUT_MS) {
    goScreen(SCR_HOME);
  }
  if (SCREEN_TIMEOUT_MS && oledAwake && (now2 - lastActivity > SCREEN_TIMEOUT_MS)) {
    setOledPower(false);
  }
}

static void centerText(const char* str, int y, int size) {
  int16_t x1, y1; uint16_t w, h;
  oled.setTextSize(size);
  oled.getTextBounds(str, 0, y, &x1, &y1, &w, &h);
  oled.setCursor((128 - (int)w) / 2, y);
  oled.print(str);
}

static void drawScaledBitmap(int cx, int cy, const uint8_t* bitmap, uint8_t w, uint8_t h, float scale) {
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

static void drawFluidBattery(uint8_t pct, bool isChg, uint16_t tick) {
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

static void drawCarouselView(uint8_t activeMode) {
  carouselAngle += (targetAngle - carouselAngle) * 0.30f;
  if (fabsf(targetAngle - carouselAngle) < 0.02f) carouselAngle = targetAngle;
  bool isSettled = fabsf(targetAngle - carouselAngle) < 0.04f;

  oled.drawLine(0, 18, 64, 0, SSD1306_WHITE);
  oled.drawLine(64, 0, 127, 18, SSD1306_WHITE);
  oled.drawLine(0, 45, 64, 63, SSD1306_WHITE);
  oled.drawLine(64, 63, 127, 45, SSD1306_WHITE);
  oled.setTextSize(1);

  float zDepth[3];
  uint8_t order[3] = { 0, 1, 2 };
  for (uint8_t i = 0; i < 3; i++) {
    zDepth[i] = cosf(carouselAngle + i * (2.0f * PI / 3.0f));
  }
  for (uint8_t i = 0; i < 2; i++) {
    for (uint8_t j = i + 1; j < 3; j++) {
      if (zDepth[order[i]] > zDepth[order[j]]) {
        uint8_t tmp = order[i]; order[i] = order[j]; order[j] = tmp;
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
      if (beatBig) drawScaledBitmap(cx, cy, HEART_BIG, 20, 18, scale);
      else         drawScaledBitmap(cx, cy, HEART_SMALL, 16, 14, scale);
    } else if (idx == 1) {
      uint8_t walkPose = (activeMode == 1) ? (uiTick % 8) : 0;
      drawScaledBitmap(cx, cy, RUNNER_FRAMES[walkPose], 16, 20, scale);
    } else {
      float o2Pulse = (activeMode == 2 && isSettled && (uiTick % 24) < 8) ? 1.08f : 1.0f;
      drawScaledBitmap(cx, cy, ICON_O2, 18, 21, scale * o2Pulse);
    }
  }

  if (isSettled) {
    char buf[24];
    if (activeMode == 0) {
      if (lastHr > 0) {
        snprintf(buf, sizeof buf, "%u BPM", (unsigned)lastHr);
        centerText(buf, 41, 1);
        snprintf(buf, sizeof buf, "AVG %u", (unsigned)avgHr);
        centerText(buf, 50, 1);
      } else if (maxAwake && finger) centerText("Measuring...", 43, 1);
      else centerText("Place finger", 43, 1);
    } else if (activeMode == 1) {
      snprintf(buf, sizeof buf, "%u STP", (unsigned)(useSynthetic ? synSteps : steps));
      centerText(buf, 43, 1);
    } else {
      if (lastSpo2 > 0) {
        snprintf(buf, sizeof buf, "SpO2 %u%%", (unsigned)lastSpo2);
        centerText(buf, 41, 1);
        snprintf(buf, sizeof buf, "AVG %u%%", (unsigned)avgSpo2);
        centerText(buf, 50, 1);
      } else if (maxAwake && finger) centerText("Measuring...", 43, 1);
      else centerText("Place finger", 43, 1);
    }
  }
}

static void drawHeader(const char* title) {
  char pg[10];
  snprintf(pg, sizeof pg, "%s%u/%u", useSynthetic ? "SYN " : "", (unsigned)screen, (unsigned)(SCR_COUNT - 1));
  oled.setTextSize(1);
  oled.setCursor(0, 0);
  oled.print(title);
  oled.setCursor(128 - 6 * (int)strlen(pg), 0);
  oled.print(pg);
  oled.drawFastHLine(0, 10, 128, SSD1306_WHITE);
}

static void drawHint() {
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
    case SCR_HEART: drawCarouselView(0); break;
    case SCR_STEPS: drawCarouselView(1); break;
    case SCR_SPO2:  drawCarouselView(2); break;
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
    default: {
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
      if (useSynthetic) { oled.setCursor(16, 0); oled.print("SYN"); }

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