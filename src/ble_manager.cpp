#include "ble_manager.h"
#include "config.h"
#include "state.h"
#include "ui.h"
#include <NimBLEDevice.h>
#include <sys/time.h>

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

void bleInit() {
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