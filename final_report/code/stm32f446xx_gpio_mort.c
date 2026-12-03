/**
  ******************************************************************************
  * @file    stm32f446xx_gpio_mort.c
  * @author  mortamar@andrew.cmu.edu
  * @version 2.0
  * @date    June-2026
  * @brief   Controls STM32F446ze GPIO
  ******************************************************************************
  */

#include "stm32f446xx_gpio_mort.h"
#include "stm32f446xx_rcc_mort.h"

// Register addresses.
#define PORTC_BASE_ADDRESS GPIOC_BASE_MORT
#define PORTC_MODER_REGISTER (PORTC_BASE_ADDRESS + 0x0)
#define PORTC_PUPDR_REGISTER (PORTC_BASE_ADDRESS + 0xC)
#define PORTD_BASE_ADDRESS GPIOD_BASE_MORT
#define PORTD_MODER_REGISTER (PORTD_BASE_ADDRESS + 0x0)
#define PORTD_OTYPER_REGISTER (PORTD_BASE_ADDRESS + 0x4)
#define PORTD_OSPEEDR_REGISTER (PORTD_BASE_ADDRESS + 0x8)
#define PORTD_PUPDR_REGISTER (PORTD_BASE_ADDRESS + 0xC)
#define PORTD_AFR2_REGISTER (PORTD_BASE_ADDRESS + 0x24)
#define PORTF_MODER_REGISTER (GPIOF_BASE_MORT + 0x0)
#define PORTF_PUPDR_REGISTER (GPIOF_BASE_MORT + 0xC)
#define PORTF_IDR_REGISTER (GPIOF_BASE_MORT + 0x10)

// External start button, D2 / PF15. Pressing the switch connects it to ground.
void initStartButtonPin(void)
{
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOF, ENABLE);
    volatile uint32_t *reg = (volatile uint32_t *)PORTF_MODER_REGISTER;
    *reg &= ~0xC0000000U;
    reg = (volatile uint32_t *)PORTF_PUPDR_REGISTER;
    *reg = (*reg & ~0xC0000000U) | 0x40000000U;
}

uint32_t startButtonPinPressed(void)
{
    volatile uint32_t *reg = (volatile uint32_t *)PORTF_IDR_REGISTER;
    return (*reg & 0x8000U) == 0;
}
#define PORTC_IDR_REGISTER (PORTC_BASE_ADDRESS + 0x10)
#define PORTE_MODER_REGISTER (GPIOE_BASE_MORT + 0x00)
#define PORTE_OTYPER_REGISTER (GPIOE_BASE_MORT + 0x04)
#define PORTE_PUPDR_REGISTER (GPIOE_BASE_MORT + 0x0C)
#define PORTE_AFR2_REGISTER (GPIOE_BASE_MORT + 0x24)
#define PORTA_MODER_REGISTER (GPIOA_BASE_MORT + 0x00)
#define PORTA_PUPDR_REGISTER (GPIOA_BASE_MORT + 0x0C)

// Additional addresses for air LEDs and the motor.
#define PORTC_OTYPER_REGISTER (PORTC_BASE_ADDRESS + 0x04)
#define PORTC_ODR_REGISTER (PORTC_BASE_ADDRESS + 0x14)
#define PORTD_ODR_REGISTER (PORTD_BASE_ADDRESS + 0x14)
#define PORTE_ODR_REGISTER (GPIOE_BASE_MORT + 0x14)
#define PORTG_MODER_REGISTER (GPIOG_BASE_MORT + 0x00)
#define PORTG_OTYPER_REGISTER (GPIOG_BASE_MORT + 0x04)
#define PORTG_PUPDR_REGISTER (GPIOG_BASE_MORT + 0x0C)
#define PORTG_ODR_REGISTER (GPIOG_BASE_MORT + 0x14)
#define PORTF_OTYPER_REGISTER (GPIOF_BASE_MORT + 0x04)
#define PORTF_AFR1_REGISTER (GPIOF_BASE_MORT + 0x20)
#define GPIO_ODR_OFFSET ((uint32_t)0x14)

// Target LEDs: PE10, PE12, PE14.
#define PORTE_ODR_TARGET_LED_MASK ((uint32_t)0x5400)
#define PORTE_MODER_TARGET_LED_MASK ((uint32_t)0x33300000)
#define PORTE_MODER_TARGET_LED_OUTPUT ((uint32_t)0x11100000)
#define PORTE_OTYPER_TARGET_LED_MASK ((uint32_t)0x5400)
#define PORTE_PUPDR_TARGET_LED_MASK ((uint32_t)0x33300000)

// Pin masks and settings.
#define GPIO_8_MODER ((uint32_t)0x30000)
#define GPIO_8_MODER_AF ((uint32_t)0x20000)
#define GPIO_9_MODER ((uint32_t)0xC0000)
#define GPIO_9_MODER_AF ((uint32_t)0x80000)
#define GPIO_8_OTYPER ((uint32_t)0x100)
#define GPIO_8_OTYPER_PP 0x0
#define GPIO_9_OTYPER ((uint32_t)0x200)
#define GPIO_9_OTYPER_PP 0x0
#define GPIO_8_OSPEEDR_HIGH_SPEED ((uint32_t)0x30000)
#define GPIO_9_OSPEEDR_HIGH_SPEED ((uint32_t)0xC0000)
#define GPIO_8_PUPDR ((uint32_t)0x30000)
#define GPIO_8_PUPDR_PU ((uint32_t)0x10000)
#define GPIO_9_PUPDR ((uint32_t)0xC0000)
#define GPIO_9_PUPDR_PU ((uint32_t)0x40000)
#define GPIO_8_AFR2_SET_ALL 0xF  // 0xF + 0xF0 masks AFR2 bits 3-0 and 7-4: clear PD8/PD9 function selections
#define GPIO_8_AFR2_AF7 0x7
#define GPIO_9_AFR2_SET_ALL ((uint32_t)0xF0)
#define GPIO_9_AFR2_AF7 ((uint32_t)0x70)
#define GPIO_PA3_MODE_MASK ((uint32_t)0xC0)
#define GPIO_PF4_MODE_MASK ((uint32_t)0x300)
#define GPIO_PF5_MODE_MASK ((uint32_t)0xC00)
#define PORTC_MODER_PIN9_MASK ((uint32_t)0x000C0000)
#define PORTC_PUPDR_PIN9_MASK ((uint32_t)0x000C0000)
#define PORTC_PUPDR_PIN9_PULLUP ((uint32_t)0x00040000)
#define PORTC_IDR_PIN9_MASK ((uint32_t)0x200)
#define PORTC_MODER_PIN8_MASK ((uint32_t)0x00030000)
#define PORTC_PUPDR_PIN8_MASK ((uint32_t)0x00030000)
#define PORTC_PUPDR_PIN8_PULLUP ((uint32_t)0x00010000)
#define PORTC_IDR_PIN8_MASK ((uint32_t)0x100)

// D6 / PE9: fan PWM on Timer 1 channel 1, AF1.
#define PORTE_MODER_PIN9_MASK ((uint32_t)0xC0000)
#define PORTE_MODER_PIN9_AF ((uint32_t)0x80000)
#define PORTE_OTYPER_PIN9_OPEN_DRAIN ((uint32_t)0x200)
#define PORTE_PUPDR_PIN9_MASK ((uint32_t)0xC0000)
#define PORTE_AFR2_PIN9_MASK ((uint32_t)0xF0)
#define PORTE_AFR2_PIN9_AF1 ((uint32_t)0x10)

// PD12: digital input for the fan tachometer interrupt.
#define PORTD_MODER_PIN12_MASK ((uint32_t)0x03000000)
#define PORTD_PUPDR_PIN12_MASK ((uint32_t)0x03000000)
#define PORTD_PUPDR_PIN12_PULL_UP ((uint32_t)0x01000000)

// Air LEDs: PD3-PD7, PE2-PE4, PG2-PG3.
#define PORTD_ODR_AIR_LED_MASK ((uint32_t)0xF8)
#define PORTD_MODER_AIR_LED_MASK ((uint32_t)0xFFC0)
#define PORTD_MODER_AIR_LED_OUTPUT ((uint32_t)0x5540)
#define PORTD_OTYPER_AIR_LED_MASK ((uint32_t)0xF8)
#define PORTD_PUPDR_AIR_LED_MASK ((uint32_t)0xFFC0)
#define PORTE_ODR_AIR_LED_MASK ((uint32_t)0x1C)
#define PORTE_MODER_AIR_LED_MASK ((uint32_t)0x3F0)
#define PORTE_MODER_AIR_LED_OUTPUT ((uint32_t)0x150)
#define PORTE_OTYPER_AIR_LED_MASK ((uint32_t)0x1C)
#define PORTE_PUPDR_AIR_LED_MASK ((uint32_t)0x3F0)
#define PORTG_ODR_AIR_LED_MASK ((uint32_t)0x0C)
#define PORTG_MODER_AIR_LED_MASK ((uint32_t)0xF0)
#define PORTG_MODER_AIR_LED_OUTPUT ((uint32_t)0x50)
#define PORTG_OTYPER_AIR_LED_MASK ((uint32_t)0x0C)
#define PORTG_PUPDR_AIR_LED_MASK ((uint32_t)0xF0)

// Motor: PC12 = 1A, PD2 = 2A, PF6 = enable PWM.
#define PORTC_ODR_PIN12_MASK ((uint32_t)0x1000)
#define PORTC_MODER_PIN12_MASK ((uint32_t)0x03000000)
#define PORTC_MODER_PIN12_OUTPUT ((uint32_t)0x01000000)
#define PORTC_OTYPER_PIN12_MASK ((uint32_t)0x1000)
#define PORTC_PUPDR_PIN12_MASK ((uint32_t)0x03000000)
#define PORTD_ODR_PIN2_MASK ((uint32_t)0x04)
#define PORTD_MODER_PIN2_MASK ((uint32_t)0x30)
#define PORTD_MODER_PIN2_OUTPUT ((uint32_t)0x10)
#define PORTD_OTYPER_PIN2_MASK ((uint32_t)0x04)
#define PORTD_PUPDR_PIN2_MASK ((uint32_t)0x30)
#define PORTF_OTYPER_PIN6_MASK ((uint32_t)0x40)
#define PORTF_PUPDR_PIN6_MASK ((uint32_t)0x3000)
#define PORTF_AFR1_PIN6_MASK ((uint32_t)0x0F000000)
#define PORTF_AFR1_PIN6_AF3 ((uint32_t)0x03000000)
#define PORTF_MODER_PIN6_MASK ((uint32_t)0x3000)
#define PORTF_MODER_PIN6_AF ((uint32_t)0x2000)

// USART3 serial communication.
void initGpioD8D9AsAF7( void )
{
      volatile uint32_t  * reg_pointer;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOD, ENABLE);  // Turn on the clock for GPIOD

    reg_pointer = (volatile uint32_t *)PORTD_MODER_REGISTER;                             // Select the pin mode register
    *reg_pointer = *reg_pointer & (~((uint32_t)GPIO_8_MODER + (uint32_t)GPIO_9_MODER));  // 0x30000 + 0xC0000 masks bits 17-16 and 19-18; clear both PD8/PD9 mode fields
    *reg_pointer = *reg_pointer | GPIO_8_MODER_AF | GPIO_9_MODER_AF;                     // MODER bits 17-16 and 19-18 = 10: PD8 and PD9 use the peripheral selected in AFR2

    reg_pointer = (volatile uint32_t *)PORTD_OTYPER_REGISTER;                              // Select the output type register
    *reg_pointer = *reg_pointer & (~((uint32_t)GPIO_8_OTYPER + (uint32_t)GPIO_9_OTYPER));  // Clear OTYPER bits 8 and 9: PD8/PD9 use push-pull, not open-drain
    *reg_pointer = *reg_pointer | GPIO_8_OTYPER_PP | GPIO_9_OTYPER_PP;                     // Both PP constants = 0; OR adds no bits after the clear above

    reg_pointer = (volatile uint32_t *)PORTD_OSPEEDR_REGISTER;                                                // Select the output speed register
    *reg_pointer = *reg_pointer | (uint32_t)GPIO_8_OSPEEDR_HIGH_SPEED | (uint32_t)GPIO_9_OSPEEDR_HIGH_SPEED;  // OSPEEDR fields for pins 8/9 = 11: fastest output-edge setting, not USART baud rate

    reg_pointer = (volatile uint32_t *)PORTD_PUPDR_REGISTER;                              // Select the pull-up and pull-down register
    *reg_pointer = *reg_pointer & (~((uint32_t)GPIO_8_PUPDR + (uint32_t)GPIO_9_PUPDR));   // Clear PUPDR bits 17-16 and 19-18 before setting the pull-up fields
    *reg_pointer = *reg_pointer | (uint32_t)GPIO_8_PUPDR_PU | (uint32_t)GPIO_9_PUPDR_PU;  // PUPDR bits 17-16 and 19-18 = 01: enable pull-ups on PD8/PD9

     reg_pointer = (volatile uint32_t *)PORTD_AFR2_REGISTER;                                            // Select the alternate function register for pins 8-15
    *reg_pointer = *reg_pointer & (~((uint32_t)GPIO_8_AFR2_SET_ALL	+ (uint32_t)GPIO_9_AFR2_SET_ALL));  // 0xF + 0xF0 masks AFR2 bits 3-0 and 7-4: clear PD8/PD9 function selections
    *reg_pointer = *reg_pointer | (uint32_t)GPIO_8_AFR2_AF7 | (uint32_t)GPIO_9_AFR2_AF7;                // 7 in bits 3-0 selects PD8 AF7 = USART3 TX; 0x70 puts 7 in bits 7-4 for PD9 RX

}

// Analog inputs: ball, hand and lever.
void initGpioA3AsAnalog(void)
{
    volatile uint32_t * reg_pointer;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    reg_pointer = (volatile uint32_t *)PORTA_MODER_REGISTER;
    *reg_pointer = *reg_pointer & ~GPIO_PA3_MODE_MASK;
    *reg_pointer = *reg_pointer | GPIO_PA3_MODE_MASK;  // PA3 mode = 11, analog.
    reg_pointer = (volatile uint32_t *)PORTA_PUPDR_REGISTER;
    *reg_pointer = *reg_pointer & ~GPIO_PA3_MODE_MASK; // No internal pull.
}

// Hand Sharp output: CN12 pin 38 / PF4, ADC3 channel 14.
void initGpioF4AsAnalog(void)
{
    volatile uint32_t * reg_pointer;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOF, ENABLE);
    reg_pointer = (volatile uint32_t *)PORTF_MODER_REGISTER;
    *reg_pointer = *reg_pointer & ~GPIO_PF4_MODE_MASK;
    *reg_pointer = *reg_pointer | GPIO_PF4_MODE_MASK;  // PF4 mode = 11, analog.
    reg_pointer = (volatile uint32_t *)PORTF_PUPDR_REGISTER;
    *reg_pointer = *reg_pointer & ~GPIO_PF4_MODE_MASK; // No internal pull.
}

// Pumping lever wiper: CN12 pin 36 / PF5, ADC3 channel 15.
void initGpioF5AsAnalog(void)
{
    volatile uint32_t * reg_pointer;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOF, ENABLE);
    reg_pointer = (volatile uint32_t *)PORTF_MODER_REGISTER;
    *reg_pointer = *reg_pointer & ~GPIO_PF5_MODE_MASK;
    *reg_pointer = *reg_pointer | GPIO_PF5_MODE_MASK; // Bits 11:10 = 11: analog.
    reg_pointer = (volatile uint32_t *)PORTF_PUPDR_REGISTER;
    *reg_pointer = *reg_pointer & ~GPIO_PF5_MODE_MASK; // No internal pull.
}

// Clock END sensor: CN8 pin 4 / PC9 (D44).
void initGpioC9AsInput(void)
{
    volatile uint32_t * reg_pointer;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);

    reg_pointer = (volatile uint32_t *)PORTC_MODER_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTC_MODER_PIN9_MASK; // Bits 19:18 = 00: input.

    reg_pointer = (volatile uint32_t *)PORTC_PUPDR_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTC_PUPDR_PIN9_MASK;
    *reg_pointer = *reg_pointer | PORTC_PUPDR_PIN9_PULLUP; // Bits 19:18 = 01: pull up to 3.3 V.
}

// Clock START sensor: CN8 pin 2 / PC8 (D43).
void initGpioC8AsInput(void)
{
    volatile uint32_t * reg_pointer;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);
    reg_pointer = (volatile uint32_t *)PORTC_MODER_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTC_MODER_PIN8_MASK; // Bits 17:16 = 00: input.
    reg_pointer = (volatile uint32_t *)PORTC_PUPDR_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTC_PUPDR_PIN8_MASK;
    *reg_pointer = *reg_pointer | PORTC_PUPDR_PIN8_PULLUP; // Bits 17:16 = 01: pull-up.
}

uint32_t readGpioC8(void)
{
    volatile uint32_t * reg_pointer;

    reg_pointer = (volatile uint32_t *)PORTC_IDR_REGISTER;
    if((*reg_pointer & PORTC_IDR_PIN8_MASK) != 0)
    {
        return 1;
    }
    else
    {
        return 0;
    }
}

uint32_t readGpioC9(void)
{
    volatile uint32_t * reg_pointer;

    reg_pointer = (volatile uint32_t *)PORTC_IDR_REGISTER;
    if((*reg_pointer & PORTC_IDR_PIN9_MASK) != 0)
    {
        return 1;
    }
    else
    {
        return 0;
    }
}

// Fan PWM control input; the fan supplies the pull-up.
void initGpioE9AsFanOutput(void)
{
    volatile uint32_t * reg_pointer;

    // Use open-drain for the four-wire fan's PWM control input.
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOE, ENABLE);
    reg_pointer = (volatile uint32_t *)PORTE_OTYPER_REGISTER;
    *reg_pointer = *reg_pointer | PORTE_OTYPER_PIN9_OPEN_DRAIN;
    reg_pointer = (volatile uint32_t *)PORTE_PUPDR_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTE_PUPDR_PIN9_MASK;
    reg_pointer = (volatile uint32_t *)PORTE_AFR2_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTE_AFR2_PIN9_MASK;
    *reg_pointer = *reg_pointer | PORTE_AFR2_PIN9_AF1;
    reg_pointer = (volatile uint32_t *)PORTE_MODER_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTE_MODER_PIN9_MASK;
    *reg_pointer = *reg_pointer | PORTE_MODER_PIN9_AF;
}

void initGpioD12AsFanTachInput(void)
{
    volatile uint32_t * reg_pointer;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOD, ENABLE);
    reg_pointer = (volatile uint32_t *)PORTD_MODER_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTD_MODER_PIN12_MASK; // Bits 25:24 = 00: input.
    reg_pointer = (volatile uint32_t *)PORTD_PUPDR_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTD_PUPDR_PIN12_MASK;
    *reg_pointer = *reg_pointer | PORTD_PUPDR_PIN12_PULL_UP; // Bits 25:24 = 01: internal pull-up for the open-collector tach output.
}

void initGpioAirLEDs(void)
{
    volatile uint32_t * reg_pointer;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOD, ENABLE);
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOE, ENABLE);
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOG, ENABLE);

    // PD3-PD7: initially LOW, output, push-pull, no internal pull.
    reg_pointer = (volatile uint32_t *)PORTD_ODR_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTD_ODR_AIR_LED_MASK;
    reg_pointer = (volatile uint32_t *)PORTD_MODER_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTD_MODER_AIR_LED_MASK;
    *reg_pointer = *reg_pointer | PORTD_MODER_AIR_LED_OUTPUT;
    reg_pointer = (volatile uint32_t *)PORTD_OTYPER_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTD_OTYPER_AIR_LED_MASK;
    reg_pointer = (volatile uint32_t *)PORTD_PUPDR_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTD_PUPDR_AIR_LED_MASK;

    // PE2-PE4: same output settings.
    reg_pointer = (volatile uint32_t *)PORTE_ODR_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTE_ODR_AIR_LED_MASK;
    reg_pointer = (volatile uint32_t *)PORTE_MODER_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTE_MODER_AIR_LED_MASK;
    *reg_pointer = *reg_pointer | PORTE_MODER_AIR_LED_OUTPUT;
    reg_pointer = (volatile uint32_t *)PORTE_OTYPER_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTE_OTYPER_AIR_LED_MASK;
    reg_pointer = (volatile uint32_t *)PORTE_PUPDR_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTE_PUPDR_AIR_LED_MASK;

    // PG2-PG3: same output settings.
    reg_pointer = (volatile uint32_t *)PORTG_ODR_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTG_ODR_AIR_LED_MASK;
    reg_pointer = (volatile uint32_t *)PORTG_MODER_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTG_MODER_AIR_LED_MASK;
    *reg_pointer = *reg_pointer | PORTG_MODER_AIR_LED_OUTPUT;
    reg_pointer = (volatile uint32_t *)PORTG_OTYPER_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTG_OTYPER_AIR_LED_MASK;
    reg_pointer = (volatile uint32_t *)PORTG_PUPDR_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTG_PUPDR_AIR_LED_MASK;
}

void initGpioTargetLEDs(void)
{
    volatile uint32_t * reg_pointer;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOE, ENABLE);
    // Initially LOW, digital output, push-pull, no internal pull.
    reg_pointer = (volatile uint32_t *)PORTE_ODR_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTE_ODR_TARGET_LED_MASK;
    reg_pointer = (volatile uint32_t *)PORTE_MODER_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTE_MODER_TARGET_LED_MASK;
    *reg_pointer = *reg_pointer | PORTE_MODER_TARGET_LED_OUTPUT;
    reg_pointer = (volatile uint32_t *)PORTE_OTYPER_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTE_OTYPER_TARGET_LED_MASK;
    reg_pointer = (volatile uint32_t *)PORTE_PUPDR_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTE_PUPDR_TARGET_LED_MASK;
}

void writeGpioOutput(uint32_t port, uint32_t pinMask, uint32_t value)
{
    volatile uint32_t * reg_pointer;

    reg_pointer = (volatile uint32_t *)(port + GPIO_ODR_OFFSET);
    if(value == 0)
    {
        *reg_pointer = *reg_pointer & ~pinMask;
    }
    else
    {
        *reg_pointer = *reg_pointer | pinMask;
    }
}

void initGpioC12D2AsMotorOutputs(void)
{
    volatile uint32_t * reg_pointer;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOD, ENABLE);

    reg_pointer = (volatile uint32_t *)PORTC_ODR_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTC_ODR_PIN12_MASK;
    reg_pointer = (volatile uint32_t *)PORTC_MODER_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTC_MODER_PIN12_MASK;
    *reg_pointer = *reg_pointer | PORTC_MODER_PIN12_OUTPUT;
    reg_pointer = (volatile uint32_t *)PORTC_OTYPER_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTC_OTYPER_PIN12_MASK;
    reg_pointer = (volatile uint32_t *)PORTC_PUPDR_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTC_PUPDR_PIN12_MASK;

    reg_pointer = (volatile uint32_t *)PORTD_ODR_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTD_ODR_PIN2_MASK;
    reg_pointer = (volatile uint32_t *)PORTD_MODER_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTD_MODER_PIN2_MASK;
    *reg_pointer = *reg_pointer | PORTD_MODER_PIN2_OUTPUT;
    reg_pointer = (volatile uint32_t *)PORTD_OTYPER_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTD_OTYPER_PIN2_MASK;
    reg_pointer = (volatile uint32_t *)PORTD_PUPDR_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTD_PUPDR_PIN2_MASK;
}

void initGpioF6AsMotorPWM(void)
{
    volatile uint32_t * reg_pointer;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOF, ENABLE);
    reg_pointer = (volatile uint32_t *)PORTF_OTYPER_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTF_OTYPER_PIN6_MASK; // Push-pull.
    reg_pointer = (volatile uint32_t *)PORTF_PUPDR_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTF_PUPDR_PIN6_MASK; // No internal pull.
    reg_pointer = (volatile uint32_t *)PORTF_AFR1_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTF_AFR1_PIN6_MASK;
    *reg_pointer = *reg_pointer | PORTF_AFR1_PIN6_AF3;
    reg_pointer = (volatile uint32_t *)PORTF_MODER_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTF_MODER_PIN6_MASK;
    *reg_pointer = *reg_pointer | PORTF_MODER_PIN6_AF;
}

void writeGpioMotor1A(uint32_t value)
{
    writeGpioOutput(GPIOC_BASE_MORT, PORTC_ODR_PIN12_MASK, value);
}

void writeGpioMotor2A(uint32_t value)
{
    writeGpioOutput(GPIOD_BASE_MORT, PORTD_ODR_PIN2_MASK, value);
}
