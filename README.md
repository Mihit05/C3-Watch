# C3Watch

A compact, low-power smartwatch prototype built on the **Seeed XIAO ESP32-C3**, featuring a 24 FPS animated OLED UI, multi-sensor health and motion tracking, ambient auto-brightness, and real-time Bluetooth Low Energy (BLE) telemetry synced to a companion Web Bluetooth dashboard (`WatchServer.html`).

## ✨ Features
- **24 FPS Fluid OLED UI (`SSD1306` 128×64):** 3D perspective carousel for Heart Rate, Steps, and SpO2, plus a home clock face with an animated fluid battery gauge and BLE connect/disconnect splash screens.
- **Heart Rate & SpO2 (`MAX30102`):** Tracks live and running-average BPM/SpO2 using a **5-minute power-saving duty cycle** (15s active measurement window, then ~0.7 µA hardware shutdown) and tuned LED current (~4 mA) to avoid sensor saturation.
- **Step Counter & Raise-to-Wake (`MPU6050`):** 50 Hz high-pass filtered step detection and wrist-orientation wake gesture with cooldown logic.
- **Auto-Brightness (`BH1750`):** Continuously maps ambient lux readings to smooth OLED contrast adjustments.
- **Battery & Power Management:** Reads LiPo voltage via a 2:1 divider on `GPIO2`, maps voltage to percentage using a calibrated discharge curve, detects charging state from voltage slope, and sleeps the display after 30s idle.
- **BLE & Web Companion App (`NimBLE-Arduino 2.x`):** Streams packed binary `SensorPacket` notifications and standard BLE Battery Service (`0x180F` / `0x2A19`). Supports time sync, custom text notifications, step resets, and a hidden synthetic-data toggle via `WatchServer.html`.

## 🛠 Hardware Stack
| Component | Interface / Pin | Purpose |
| :--- | :--- | :--- |
| **Seeed XIAO ESP32-C3** | Main MCU | Processing, BLE 5.0, power management |
| **SSD1306 (128×64)** | I2C (`0x3C`) — SDA `6`, SCL `7` | 24 FPS OLED display |
| **MPU6050** | I2C (`0x68`) | Step counting & raise-to-wake |
| **BH1750** | I2C (`0x23`) | Ambient light / auto-brightness |
| **MAX30102** | I2C (`0x57`) | Heart rate & SpO2 (duty-cycled) |
| **Push Button** | `GPIO3` (Input Pull-up) | Short press: next screen · Long press: home |
| **LiPo Voltage Divider** | `GPIO2` (ADC, 2:1) | Battery % & charging detection |

> *Note: The I2C bus runs at 50 kHz for stable MAX30102 communication on mixed 1.8V/3.3V pull-ups.*

## 📁 Project Structure
```text
C3Watch/
├── platformio.ini        # Board config & library dependencies
├── include/
│   ├── config.h          # Pins, I2C addresses, tuning constants, BLE UUIDs
│   ├── bitmaps.h         # PROGMEM icons, runner frames, BLE splash art
│   ├── state.h           # Shared firmware state declarations
│   ├── sensors.h         # Sensor driver & DSP declarations
│   ├── battery.h         # Battery monitor declarations
│   ├── ble_manager.h     # BLE server & callback declarations
│   └── ui.h              # OLED display, button & animation declarations
├── src/
│   ├── main.cpp          # setup() / loop() & global definitions
│   ├── sensors.cpp       # MAX30102, MPU6050, BH1750, step & synthetic logic
│   ├── battery.cpp       # ADC sampling & charging detection
│   ├── ble_manager.cpp   # NimBLE GATT server & command handlers
│   └── ui.cpp            # 24 FPS 3D carousel, clock, fluid battery & auto-brightness
├── Hardware/             # KiCad schematic & PCB files
└── WatchServer.html      # Web Bluetooth companion dashboard
# C3-Watch
Low-power Seeed XIAO ESP32-C3 smartwatch with a 24 FPS 3D-carousel OLED UI, duty-cycled MAX30102 HR/SpO2, MPU6050 raise-to-wake &amp; step counter, BH1750 auto-brightness, and a BLE Web App dashboard.
