#include <stdint.h>

#ifndef SENSORS_H
#define SENSORS_H

void initSensors(void);

uint32_t readClockStart(void);
uint32_t readClockEnd(void);
uint32_t readStartButton(void);

uint32_t readLeverSensor(void);

uint32_t calculateSharpDistanceCm(uint32_t reading);
uint32_t readHandSensor(void);

uint32_t readBallSensor(void);
uint32_t readFilteredBallSensor(void);
uint32_t calculateBallDistanceMm(uint32_t reading);
uint32_t updateGameBallFilter(uint32_t reading);
uint32_t readBallTarget(void);
void resetBallFilter(void);

void checkFanRPMEvent(void);

#endif
