#pragma once
#include <Arduino.h>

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

// ---- BLE UUIDs ----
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

enum Screen : uint8_t { SCR_HOME, SCR_HEART, SCR_STEPS, SCR_SPO2, SCR_BATT, SCR_COUNT };