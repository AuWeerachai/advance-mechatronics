#include <stdint.h>

#ifndef MOTOR_H
#define MOTOR_H

void initFan(void);
void initMotor(void);

void writeFanDuty(uint32_t duty);
void writeMotorPower(int32_t power);

#endif
