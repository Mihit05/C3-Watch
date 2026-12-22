#pragma once
#include "include/config.h"

bool probe(uint8_t addr);
bool readReg(uint8_t addr, uint8_t reg, uint8_t &val);
bool writeReg(uint8_t addr, uint8_t reg, uint8_t val);

void sensorsInit();
bool readLux(uint16_t &lux);
bool readMpu(int16_t &ax, int16_t &ay, int16_t &az);

void maxSleep();
void maxWake();
bool maxInit();
void maxPoll();
void stepPoll();
void readSensors(SensorPacket &p);