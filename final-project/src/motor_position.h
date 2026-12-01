#ifndef MOTOR_POSITION_H
#define MOTOR_POSITION_H

#include <stdint.h>

float motorTargetCounts(uint32_t elapsed, uint32_t duration, int32_t counts);
int32_t motorPowerMagnitude(float error, float velocity, float kp, float kd);
void startClockArm(uint32_t now);
void homeClockArm(uint32_t now);
void stopClockArm(void);
// Returns zero on a stall, wrong direction or missed home sensor.
uint32_t updateClockArm(uint32_t now);

#endif
