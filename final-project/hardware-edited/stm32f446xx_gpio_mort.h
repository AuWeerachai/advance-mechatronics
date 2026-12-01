#ifndef __STM32F446XX_GPIO_MORT_H_
#define __STM32F446XX_GPIO_MORT_H_

#include <stdint.h>
#include "stm32f446xx_mort.h"

// USART3 serial communication.
void initGpioD8D9AsAF7(void);

// Analog inputs: ball, hand and lever.
void initGpioA3AsAnalog(void);
void initGpioC0AsAnalog(void);
void initGpioC3AsAnalog(void);

// Clock START (PC8 / D43) and END (PC9 / D44) sensor inputs.
void initGpioC8AsInput(void);
void initGpioC9AsInput(void);
uint32_t readGpioC8(void);
uint32_t readGpioC9(void);

// Fan PWM control input on D6 / PE9.
void initGpioE9AsFanOutput(void);

// Report tachometer connection; only initialized when FAN_TACH_CONNECTED is 1.
void initGpioD12AsFanTachInput(void);

// Air LEDs and the motor pins from the wiring image.
void initGpioAirLEDs(void);
void initGpioTargetLEDs(void);
void writeGpioOutput(uint32_t port, uint32_t pinMask, uint32_t value);
void initGpioC12D2AsMotorOutputs(void);
void initGpioF6AsMotorPWM(void);
void writeGpioMotor1A(uint32_t value);
void writeGpioMotor2A(uint32_t value);

void initStartButtonPin(void);
uint32_t startButtonPinPressed(void);

#endif
