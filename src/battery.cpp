#include "battery.h"
#include "config.h"
#include "state.h"
#include <math.h>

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