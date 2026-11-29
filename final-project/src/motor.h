#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>

void initFan(void);
// Fan PWM command: 0 to 1000 represents 0% to 100% HIGH time.
void writeFanDuty(uint32_t duty);

void initMotor(void);
// -1000 to 1000: sign chooses 1A/2A polarity, magnitude sets enable PWM duty.
void writeMotorPower(int32_t power);

#endif
