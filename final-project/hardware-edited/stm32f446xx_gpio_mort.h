#ifndef __STM32F446XX_GPIO_MORT_H_
#define __STM32F446XX_GPIO_MORT_H_

#include <stdint.h>
#include "stm32f446xx_mort.h"

// START button: PF15, active LOW.
void initStartButtonPin(void);
uint32_t startButtonPinPressed(void);

// USART3 serial communication.
void initGpioD8D9AsAF7(void);

// ADC3 inputs: PA3 ball, PF4 hand, PF5 lever.
void initGpioA3AsAnalog(void);
void initGpioF4AsAnalog(void);
void initGpioF5AsAnalog(void);

// Clock START (PC8 / D43) and END (PC9 / D44) sensor inputs.
void initGpioC8AsInput(void);
void initGpioC9AsInput(void);
uint32_t readGpioC8(void);
uint32_t readGpioC9(void);

// Fan PWM control input on D6 / PE9.
void initGpioE9AsFanOutput(void);

// Fan tachometer pulse input on PD12.
void initGpioD12AsFanTachInput(void);

// Air and target LEDs.
void initGpioAirLEDs(void);
void initGpioTargetLEDs(void);
void writeGpioOutput(uint32_t port, uint32_t pinMask, uint32_t value);

// Clock arm: PC12 / PD2 set direction, PF6 supplies PWM.
void initGpioC12D2AsMotorOutputs(void);
void initGpioF6AsMotorPWM(void);
void writeGpioMotor1A(uint32_t value);
void writeGpioMotor2A(uint32_t value);

#endif
