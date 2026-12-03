#include <stdint.h>

#ifndef CLOCK_CONTROL_H
#define CLOCK_CONTROL_H

void startClockArm(uint32_t now);
void homeClockArm(uint32_t now);
uint32_t updateClockArm(uint32_t now);
void stopClockArm(void);

float motorTargetCounts(uint32_t elapsed, uint32_t duration, int32_t counts);
int32_t motorPowerMagnitude(float error, float velocity, float kp, float kd);

#endif
