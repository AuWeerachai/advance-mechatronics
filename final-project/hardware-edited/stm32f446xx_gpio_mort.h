#include <stdint.h>
#include "stm32f446xx_mort.h"

#ifndef __STM32F446XX_GPIO_MORT_H_
#define __STM32F446XX_GPIO_MORT_H_

void initStartButtonPin(void);
uint32_t startButtonPinPressed(void);

void initGpioD8D9AsAF7(void);

void initGpioA3AsAnalog(void);
void initGpioF4AsAnalog(void);
void initGpioF5AsAnalog(void);

void initGpioC8AsInput(void);
void initGpioC9AsInput(void);
uint32_t readGpioC8(void);
uint32_t readGpioC9(void);

void writeGpioOutput(uint32_t port, uint32_t pinMask, uint32_t value);

void initGpioE9AsFanOutput(void);
void initGpioD12AsFanTachInput(void);

void initGpioC12D2AsMotorOutputs(void);
void initGpioF6AsMotorPWM(void);
void writeGpioMotor1A(uint32_t value);
void writeGpioMotor2A(uint32_t value);

void initGpioTargetLEDs(void);
void initGpioAirLEDs(void);

#endif
