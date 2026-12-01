#ifndef FAN_CONTROL_H
#define FAN_CONTROL_H

#include <stdint.h>

void initFanControl(void);
void setFanDutyLimit(uint32_t limit);
// Zero stops the fan; nonzero requests are limited to the measured running range.
uint32_t setFanTargetRPM(uint32_t rpm);
uint32_t readFanTargetRPM(void);
uint32_t readFanDuty(void);
// Call once for each new tachometer RPM measurement.
uint32_t updateFanRPM(uint32_t measuredRPM);
// Map 20-54 cm from minimumDuty to full PWM (1000). A missing hand reads 0.
uint32_t calculateHandFanDuty(uint32_t handDistance, uint32_t minimumDuty);
// Apply the hand command to the fan's PWM output.
uint32_t updateFanFromHand(uint32_t handDistance, uint32_t airLevel);

#endif
