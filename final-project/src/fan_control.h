#include <stdint.h>

#ifndef FAN_CONTROL_H
#define FAN_CONTROL_H

void initFanControl(void);
uint32_t setFanTargetRPM(uint32_t rpm);
uint32_t readFanTargetRPM(void);
uint32_t readFanDuty(void);
uint32_t updateFanRPM(uint32_t measuredRPM);

uint32_t calculateHandFanDuty(uint32_t handDistance, uint32_t minimumDuty);
uint32_t updateFanFromHand(uint32_t handDistance, uint32_t airLevel);

#endif
