#ifndef SENSORS_H
#define SENSORS_H
#include <stdint.h>

void initSensors(void);
void resetBallFilter(void);
// Update once per sample; returns confirmed band: 0 = none, 1 = top, 2 = middle, 3 = bottom.
uint32_t updateBallFilter(uint32_t reading);
uint32_t readBallTarget(void);
uint32_t readFilteredBallSensor(void);
// Adafruit 1190 switch: normalized 1 = pressed, 0 = released. GPIO assignment pending.
uint32_t readStartButton(void);
uint32_t readBallSensor(void);
uint32_t readHandSensor(void);
// Hand estimate, 20-70 cm; returns 0 outside the hand calibration's raw band.
uint32_t calculateSharpDistanceCm(uint32_t reading);
// Ball center estimate in mm; extends end segments outside measured calibration points.
uint32_t calculateBallDistanceMm(uint32_t reading);
uint32_t readLeverSensor(void);
uint32_t readClockStart(void);
uint32_t readClockEnd(void);

// Post a fan RPM reading when its sampling interval has elapsed.
void checkFanRPMEvent(void);

#endif
