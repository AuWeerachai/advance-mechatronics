#ifndef __STM32F446XX_INTERRUPTCONTROLLER_MORT_H_
#define __STM32F446XX_INTERRUPTCONTROLLER_MORT_H_

#include "stm32f446xx_mort.h"

void initMotorEncoder(void);
uint32_t readMotorEncoderPins(void);
int32_t readMotorEncoder(void);
void initFanTachInterrupt(void);
uint32_t readFanTachPulses(void);
uint32_t readFanTachPeriodUs(void);
void EXTI15_10_IRQHandler(void);

#endif
