#ifndef __STM32F446XX_GPIO_MORT_H_
#define __STM32F446XX_GPIO_MORT_H_

#include <stdint.h>
#include "stm32f446xx_mort.h"

// USART3 serial communication.
void initGpioD8D9AsAF7(void);

// Analog inputs: ball, hand and lever.
void initGpioA3AsAnalog(void);
void initGpioC0AsAnalog(void);
void initGpioF7AsAnalog(void);

// Motor HOME (PF14) and END (PF15) sensor inputs.
void initGpioF14AsInput(void);
void initGpioF15AsInput(void);
uint32_t readGpioF14(void);
uint32_t readGpioF15(void);

// Fan PWM control input on D6 / PE9.
void initGpioE9AsFanOutput(void);

// Report tachometer connection; only initialized when FAN_TACH_CONNECTED is 1.
void initGpioD12AsFanTachInput(void);

// Air LEDs and the motor pins from the wiring image.
void initGpioAirLEDs(void);
void writeGpioOutput(uint32_t port, uint32_t pinMask, uint32_t value);
void initGpioC12D2AsMotorOutputs(void);
void initGpioF6AsMotorPWM(void);
void writeGpioMotor1A(uint32_t value);
void writeGpioMotor2A(uint32_t value);

#endif
