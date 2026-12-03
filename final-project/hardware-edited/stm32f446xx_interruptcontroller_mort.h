#ifndef __STM32F446XX_INTERRUPTCONTROLLER_MORT_H_
#define __STM32F446XX_INTERRUPTCONTROLLER_MORT_H_

#include "stm32f446xx_mort.h"

// Clock arm encoder: PC10 and PC11.
void initMotorEncoder(void);
uint32_t readMotorEncoderPins(void);
int32_t readMotorEncoder(void);

// Fan tachometer: PD12.
void initFanTachInterrupt(void);
uint32_t readFanTachPulses(void);
uint32_t readFanTachPeriodUs(void);

// Shared interrupt handler for both inputs.
void EXTI15_10_IRQHandler(void);

#endif
