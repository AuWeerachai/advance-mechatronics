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

// REGISTER ADDRESS
// byte offsets from each GPIO port base
#define PORTA_MODER_REGISTER    (GPIOA_BASE_MORT + 0x00)// mode
#define PORTA_PUPDR_REGISTER    (GPIOA_BASE_MORT + 0x0C)// pull-up / pull-down

#define PORTC_MODER_REGISTER    (GPIOC_BASE_MORT + 0x00)// mode
#define PORTC_OTYPER_REGISTER   (GPIOC_BASE_MORT + 0x04)// output type
#define PORTC_PUPDR_REGISTER    (GPIOC_BASE_MORT + 0x0C)// pull-up / pull-down
#define PORTC_IDR_REGISTER      (GPIOC_BASE_MORT + 0x10)// input data
#define PORTC_ODR_REGISTER      (GPIOC_BASE_MORT + 0x14)// output data

#define PORTD_MODER_REGISTER    (GPIOD_BASE_MORT + 0x00)// mode
#define PORTD_OTYPER_REGISTER   (GPIOD_BASE_MORT + 0x04)// output type
#define PORTD_OSPEEDR_REGISTER  (GPIOD_BASE_MORT + 0x08)// output speed
#define PORTD_PUPDR_REGISTER    (GPIOD_BASE_MORT + 0x0C)// pull-up / pull-down
#define PORTD_ODR_REGISTER      (GPIOD_BASE_MORT + 0x14)// output data
#define PORTD_AFR2_REGISTER     (GPIOD_BASE_MORT + 0x24)// alternate function, pins 8-15

#define PORTE_MODER_REGISTER    (GPIOE_BASE_MORT + 0x00)// mode
#define PORTE_OTYPER_REGISTER   (GPIOE_BASE_MORT + 0x04)// output type
#define PORTE_PUPDR_REGISTER    (GPIOE_BASE_MORT + 0x0C)// pull-up / pull-down
#define PORTE_ODR_REGISTER      (GPIOE_BASE_MORT + 0x14)// output data
#define PORTE_AFR2_REGISTER     (GPIOE_BASE_MORT + 0x24)// alternate function, pins 8-15

#define PORTF_MODER_REGISTER    (GPIOF_BASE_MORT + 0x00)// mode
#define PORTF_OTYPER_REGISTER   (GPIOF_BASE_MORT + 0x04)// output type
#define PORTF_PUPDR_REGISTER    (GPIOF_BASE_MORT + 0x0C)// pull-up / pull-down
#define PORTF_IDR_REGISTER      (GPIOF_BASE_MORT + 0x10)// input data
#define PORTF_AFR1_REGISTER     (GPIOF_BASE_MORT + 0x20)// alternate function, pins 0-7

#define PORTG_MODER_REGISTER    (GPIOG_BASE_MORT + 0x00)// mode
#define PORTG_OTYPER_REGISTER   (GPIOG_BASE_MORT + 0x04)// output type
#define PORTG_PUPDR_REGISTER    (GPIOG_BASE_MORT + 0x0C)// pull-up / pull-down
#define PORTG_ODR_REGISTER      (GPIOG_BASE_MORT + 0x14)// output data

#define GPIO_ODR_OFFSET ((uint32_t)0x14) // output data offset for writeGpioOutput


// FLAGS

// PF15 (D2), start button, LOW when pressed
#define PORTF_MODER_PIN15_MASK   0xC0000000 // bits 31:30, clear to 0b00 for input
#define PORTF_PUPDR_PIN15_MASK   0xC0000000 // bits 31:30, pull setting mask
#define PORTF_PUPDR_PIN15_PULLUP 0x40000000 // bits 31:30 = 0b01, pull-up
#define PORTF_IDR_PIN15_MASK     0x8000     // bit 15, read button level

// PD8 = USART3 TX, PD9 = USART3 RX. this is used for debugging. We don't use for demo
#define GPIO_8_MODER              ((uint32_t)0x30000) // bits 17:16, PD8 mode mask
#define GPIO_8_MODER_AF           ((uint32_t)0x20000) // bits 17:16 = 0b10, alternate function
#define GPIO_9_MODER              ((uint32_t)0xC0000) // bits 19:18, PD9 mode mask
#define GPIO_9_MODER_AF           ((uint32_t)0x80000) // bits 19:18 = 0b10, alternate function
#define GPIO_8_OTYPER             ((uint32_t)0x100)   // bit 8, PD8 output type
#define GPIO_8_OTYPER_PP          0x0                 // bit 8 = 0b0, push-pull
#define GPIO_9_OTYPER             ((uint32_t)0x200)   // bit 9, PD9 output type
#define GPIO_9_OTYPER_PP          0x0                 // bit 9 = 0b0, push-pull
#define GPIO_8_OSPEEDR_HIGH_SPEED ((uint32_t)0x30000) // bits 17:16 = 0b11, fastest output edges
#define GPIO_9_OSPEEDR_HIGH_SPEED ((uint32_t)0xC0000) // bits 19:18 = 0b11, fastest output edges
#define GPIO_8_PUPDR              ((uint32_t)0x30000) // bits 17:16, PD8 pull mask
#define GPIO_8_PUPDR_PU           ((uint32_t)0x10000) // bits 17:16 = 0b01, pull-up
#define GPIO_9_PUPDR              ((uint32_t)0xC0000) // bits 19:18, PD9 pull mask
#define GPIO_9_PUPDR_PU           ((uint32_t)0x40000) // bits 19:18 = 0b01, pull-up
#define GPIO_8_AFR2_SET_ALL       0xF                 // bits 3:0, PD8 function mask
#define GPIO_8_AFR2_AF7           0x7                 // bits 3:0 = 0b0111, USART3 TX
#define GPIO_9_AFR2_SET_ALL       ((uint32_t)0xF0)    // bits 7:4, PD9 function mask
#define GPIO_9_AFR2_AF7           ((uint32_t)0x70)    // bits 7:4 = 0b0111, USART3 RX

// PA3, ball ADC input
#define PORTA_MODER_PIN3_MASK   0xC0 // bits 7:6, mode mask
#define PORTA_MODER_PIN3_ANALOG 0xC0 // bits 7:6 = 0b11, analog
#define PORTA_PUPDR_PIN3_MASK   0xC0 // bits 7:6, clear to 0b00 for no pull

// PF4, hand ADC input
#define PORTF_MODER_PIN4_MASK   0x300 // bits 9:8, mode mask
#define PORTF_MODER_PIN4_ANALOG 0x300 // bits 9:8 = 0b11, analog
#define PORTF_PUPDR_PIN4_MASK   0x300 // bits 9:8, clear to 0b00 for no pull

// PF5, lever ADC input
#define PORTF_MODER_PIN5_MASK   0xC00 // bits 11:10, mode mask
#define PORTF_MODER_PIN5_ANALOG 0xC00 // bits 11:10 = 0b11, analog
#define PORTF_PUPDR_PIN5_MASK   0xC00 // bits 11:10, clear to 0b00 for no pull

// PC8, clock START sensor
#define PORTC_MODER_PIN8_MASK   ((uint32_t)0x00030000) // bits 17:16, clear to 0b00 for input
#define PORTC_PUPDR_PIN8_MASK   ((uint32_t)0x00030000) // bits 17:16, pull mask
#define PORTC_PUPDR_PIN8_PULLUP ((uint32_t)0x00010000) // bits 17:16 = 0b01, pull-up
#define PORTC_IDR_PIN8_MASK     ((uint32_t)0x100)      // bit 8, HIGH when blocked

// PC9, clock END sensor
#define PORTC_MODER_PIN9_MASK   ((uint32_t)0x000C0000) // bits 19:18, clear to 0b00 for input
#define PORTC_PUPDR_PIN9_MASK   ((uint32_t)0x000C0000) // bits 19:18, pull mask
#define PORTC_PUPDR_PIN9_PULLUP ((uint32_t)0x00040000) // bits 19:18 = 0b01, pull-up
#define PORTC_IDR_PIN9_MASK     ((uint32_t)0x200)      // bit 9, HIGH when blocked

// PE9 (D6), fan PWM
#define PORTE_MODER_PIN9_MASK        ((uint32_t)0xC0000) // bits 19:18, mode mask
#define PORTE_MODER_PIN9_AF          ((uint32_t)0x80000) // bits 19:18 = 0b10, alternate function
#define PORTE_OTYPER_PIN9_OPEN_DRAIN ((uint32_t)0x200)   // bit 9 = 0b1, open-drain
#define PORTE_PUPDR_PIN9_MASK        ((uint32_t)0xC0000) // bits 19:18, clear to 0b00 for no pull
#define PORTE_AFR2_PIN9_MASK         ((uint32_t)0xF0)    // bits 7:4, function mask
#define PORTE_AFR2_PIN9_AF1          ((uint32_t)0x10)    // bits 7:4 = 0b0001, Timer 1 channel 1

// PD12, fan tachometer pulse input
#define PORTD_MODER_PIN12_MASK    ((uint32_t)0x03000000) // bits 25:24, clear to 0b00 for input
#define PORTD_PUPDR_PIN12_MASK    ((uint32_t)0x03000000) // bits 25:24, pull mask
#define PORTD_PUPDR_PIN12_PULL_UP ((uint32_t)0x01000000) // bits 25:24 = 0b01, pull-up

// air LED1, PD4
#define PORTD_ODR_PIN4_MASK       0x10       // bit 4, output level
#define PORTD_MODER_PIN4_MASK     0x300      // bits 9:8, mode mask
#define PORTD_MODER_PIN4_OUTPUT   0x100      // bits 9:8 = 0b01, output
#define PORTD_OTYPER_PIN4_MASK    0x10       // bit 4, clear for push-pull
#define PORTD_PUPDR_PIN4_MASK     0x300      // bits 9:8, clear for no pull

// air LED2, PD5
#define PORTD_ODR_PIN5_MASK       0x20       // bit 5, output level
#define PORTD_MODER_PIN5_MASK     0xC00      // bits 11:10, mode mask
#define PORTD_MODER_PIN5_OUTPUT   0x400      // bits 11:10 = 0b01, output
#define PORTD_OTYPER_PIN5_MASK    0x20       // bit 5, clear for push-pull
#define PORTD_PUPDR_PIN5_MASK     0xC00      // bits 11:10, clear for no pull

// air LED3, PD6
#define PORTD_ODR_PIN6_MASK       0x40       // bit 6, output level
#define PORTD_MODER_PIN6_MASK     0x3000     // bits 13:12, mode mask
#define PORTD_MODER_PIN6_OUTPUT   0x1000     // bits 13:12 = 0b01, output
#define PORTD_OTYPER_PIN6_MASK    0x40       // bit 6, clear for push-pull
#define PORTD_PUPDR_PIN6_MASK     0x3000     // bits 13:12, clear for no pull

// air LED4, PD7
#define PORTD_ODR_PIN7_MASK       0x80       // bit 7, output level
#define PORTD_MODER_PIN7_MASK     0xC000     // bits 15:14, mode mask
#define PORTD_MODER_PIN7_OUTPUT   0x4000     // bits 15:14 = 0b01, output
#define PORTD_OTYPER_PIN7_MASK    0x80       // bit 7, clear for push-pull
#define PORTD_PUPDR_PIN7_MASK     0xC000     // bits 15:14, clear for no pull

// air LED5, PE3
#define PORTE_ODR_PIN3_MASK       0x08       // bit 3, output level
#define PORTE_MODER_PIN3_MASK     0xC0       // bits 7:6, mode mask
#define PORTE_MODER_PIN3_OUTPUT   0x40       // bits 7:6 = 0b01, output
#define PORTE_OTYPER_PIN3_MASK    0x08       // bit 3, clear for push-pull
#define PORTE_PUPDR_PIN3_MASK     0xC0       // bits 7:6, clear for no pull

// air LED6, PE4
#define PORTE_ODR_PIN4_MASK       0x10       // bit 4, output level
#define PORTE_MODER_PIN4_MASK     0x300      // bits 9:8, mode mask
#define PORTE_MODER_PIN4_OUTPUT   0x100      // bits 9:8 = 0b01, output
#define PORTE_OTYPER_PIN4_MASK    0x10       // bit 4, clear for push-pull
#define PORTE_PUPDR_PIN4_MASK     0x300      // bits 9:8, clear for no pull

// air LED7, PE2
#define PORTE_ODR_PIN2_MASK       0x04       // bit 2, output level
#define PORTE_MODER_PIN2_MASK     0x30       // bits 5:4, mode mask
#define PORTE_MODER_PIN2_OUTPUT   0x10       // bits 5:4 = 0b01, output
#define PORTE_OTYPER_PIN2_MASK    0x04       // bit 2, clear for push-pull
#define PORTE_PUPDR_PIN2_MASK     0x30       // bits 5:4, clear for no pull

// air LED8, PG3
#define PORTG_ODR_PIN3_MASK       0x08       // bit 3, output level
#define PORTG_MODER_PIN3_MASK     0xC0       // bits 7:6, mode mask
#define PORTG_MODER_PIN3_OUTPUT   0x40       // bits 7:6 = 0b01, output
#define PORTG_OTYPER_PIN3_MASK    0x08       // bit 3, clear for push-pull
#define PORTG_PUPDR_PIN3_MASK     0xC0       // bits 7:6, clear for no pull

// air LED9, PG2
#define PORTG_ODR_PIN2_MASK       0x04       // bit 2, output level
#define PORTG_MODER_PIN2_MASK     0x30       // bits 5:4, mode mask
#define PORTG_MODER_PIN2_OUTPUT   0x10       // bits 5:4 = 0b01, output
#define PORTG_OTYPER_PIN2_MASK    0x04       // bit 2, clear for push-pull
#define PORTG_PUPDR_PIN2_MASK     0x30       // bits 5:4, clear for no pull

// air LED10, PD3
#define PORTD_ODR_PIN3_MASK       0x08       // bit 3, output level
#define PORTD_MODER_PIN3_MASK     0xC0       // bits 7:6, mode mask
#define PORTD_MODER_PIN3_OUTPUT   0x40       // bits 7:6 = 0b01, output
#define PORTD_OTYPER_PIN3_MASK    0x08       // bit 3, clear for push-pull
#define PORTD_PUPDR_PIN3_MASK     0xC0       // bits 7:6, clear for no pull

// top target LED, PE10
#define PORTE_ODR_PIN10_MASK      0x400      // bit 10, output level
#define PORTE_MODER_PIN10_MASK    0x300000   // bits 21:20, mode mask
#define PORTE_MODER_PIN10_OUTPUT  0x100000   // bits 21:20 = 0b01, output
#define PORTE_OTYPER_PIN10_MASK   0x400      // bit 10, clear for push-pull
#define PORTE_PUPDR_PIN10_MASK    0x300000   // bits 21:20, clear for no pull

// middle target LED, PE12
#define PORTE_ODR_PIN12_MASK      0x1000     // bit 12, output level
#define PORTE_MODER_PIN12_MASK    0x3000000  // bits 25:24, mode mask
#define PORTE_MODER_PIN12_OUTPUT  0x1000000  // bits 25:24 = 0b01, output
#define PORTE_OTYPER_PIN12_MASK   0x1000     // bit 12, clear for push-pull
#define PORTE_PUPDR_PIN12_MASK    0x3000000  // bits 25:24, clear for no pull

// bottom target LED, PE14
#define PORTE_ODR_PIN14_MASK      0x4000     // bit 14, output level
#define PORTE_MODER_PIN14_MASK    0x30000000 // bits 29:28, mode mask
#define PORTE_MODER_PIN14_OUTPUT  0x10000000 // bits 29:28 = 0b01, output
#define PORTE_OTYPER_PIN14_MASK   0x4000     // bit 14, clear for push-pull
#define PORTE_PUPDR_PIN14_MASK    0x30000000 // bits 29:28, clear for no pull

// PC12, motor driver 1A
#define PORTC_ODR_PIN12_MASK     ((uint32_t)0x1000)     // bit 12, direction output level
#define PORTC_MODER_PIN12_MASK   ((uint32_t)0x03000000) // bits 25:24, mode mask
#define PORTC_MODER_PIN12_OUTPUT ((uint32_t)0x01000000) // bits 25:24 = 0b01, output
#define PORTC_OTYPER_PIN12_MASK  ((uint32_t)0x1000)     // bit 12, clear to 0b0 for push-pull
#define PORTC_PUPDR_PIN12_MASK   ((uint32_t)0x03000000) // bits 25:24, clear to 0b00 for no pull

// PD2, motor driver 2A
#define PORTD_ODR_PIN2_MASK     ((uint32_t)0x04) // bit 2, direction output level
#define PORTD_MODER_PIN2_MASK   ((uint32_t)0x30) // bits 5:4, mode mask
#define PORTD_MODER_PIN2_OUTPUT ((uint32_t)0x10) // bits 5:4 = 0b01, output
#define PORTD_OTYPER_PIN2_MASK  ((uint32_t)0x04) // bit 2, clear to 0b0 for push-pull
#define PORTD_PUPDR_PIN2_MASK   ((uint32_t)0x30) // bits 5:4, clear to 0b00 for no pull

// PF6, motor driver enable PWM
#define PORTF_OTYPER_PIN6_MASK ((uint32_t)0x40)       // bit 6, clear to 0b0 for push-pull
#define PORTF_PUPDR_PIN6_MASK  ((uint32_t)0x3000)     // bits 13:12, clear to 0b00 for no pull
#define PORTF_AFR1_PIN6_MASK   ((uint32_t)0x0F000000) // bits 27:24, function mask
#define PORTF_AFR1_PIN6_AF3    ((uint32_t)0x03000000) // bits 27:24 = 0b0011, Timer 10 channel 1
#define PORTF_MODER_PIN6_MASK  ((uint32_t)0x3000)     // bits 13:12, mode mask
#define PORTF_MODER_PIN6_AF    ((uint32_t)0x2000)     // bits 13:12 = 0b10, alternate function

// PF15 (D2), start button to ground
void initStartButtonPin(void)
{
    volatile uint32_t * reg_pointer;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOF, ENABLE);

    reg_pointer = (volatile uint32_t *)PORTF_MODER_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTF_MODER_PIN15_MASK;                               // 0b00, digital input
    reg_pointer = (volatile uint32_t *)PORTF_PUPDR_REGISTER;
    *reg_pointer = (*reg_pointer & ~PORTF_PUPDR_PIN15_MASK) | PORTF_PUPDR_PIN15_PULLUP;  // 0b01, internal pull-up
}

// read start button
uint32_t startButtonPinPressed(void)
{
    volatile uint32_t * reg_pointer;

    reg_pointer = (volatile uint32_t *)PORTF_IDR_REGISTER;
    return (*reg_pointer & PORTF_IDR_PIN15_MASK) == 0;  // PF15 LOW = pressed
}

// PD8 and PD9, USART3 serial (for debugging)
void initGpioD8D9AsAF7( void )
{
    volatile uint32_t * reg_pointer;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOD, ENABLE);

    reg_pointer = (volatile uint32_t *)PORTD_MODER_REGISTER;
    *reg_pointer = *reg_pointer & (~((uint32_t)GPIO_8_MODER + (uint32_t)GPIO_9_MODER));
    *reg_pointer = *reg_pointer | GPIO_8_MODER_AF | GPIO_9_MODER_AF;                                          // 0b10, alternate function

    reg_pointer = (volatile uint32_t *)PORTD_OTYPER_REGISTER;
    *reg_pointer = *reg_pointer & (~((uint32_t)GPIO_8_OTYPER + (uint32_t)GPIO_9_OTYPER));
    *reg_pointer = *reg_pointer | GPIO_8_OTYPER_PP | GPIO_9_OTYPER_PP;                                        // 0b0, push-pull

    reg_pointer = (volatile uint32_t *)PORTD_OSPEEDR_REGISTER;
    *reg_pointer = *reg_pointer | (uint32_t)GPIO_8_OSPEEDR_HIGH_SPEED | (uint32_t)GPIO_9_OSPEEDR_HIGH_SPEED;  // 0b11, fastest output edges

    reg_pointer = (volatile uint32_t *)PORTD_PUPDR_REGISTER;
    *reg_pointer = *reg_pointer & (~((uint32_t)GPIO_8_PUPDR + (uint32_t)GPIO_9_PUPDR));
    *reg_pointer = *reg_pointer | (uint32_t)GPIO_8_PUPDR_PU | (uint32_t)GPIO_9_PUPDR_PU;                      // 0b01, internal pull-up

    reg_pointer = (volatile uint32_t *)PORTD_AFR2_REGISTER;
    *reg_pointer = *reg_pointer & (~((uint32_t)GPIO_8_AFR2_SET_ALL + (uint32_t)GPIO_9_AFR2_SET_ALL));
    *reg_pointer = *reg_pointer | (uint32_t)GPIO_8_AFR2_AF7 | (uint32_t)GPIO_9_AFR2_AF7;                      // AF7, PD8 TX and PD9 RX
}

// PA3 (A0), ball Sharp to ADC3 channel 3
void initGpioA3AsAnalog(void)
{
    volatile uint32_t * reg_pointer;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);

    reg_pointer = (volatile uint32_t *)PORTA_MODER_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTA_MODER_PIN3_MASK);
    *reg_pointer = *reg_pointer | PORTA_MODER_PIN3_ANALOG;             // 0b11, analog input
    reg_pointer = (volatile uint32_t *)PORTA_PUPDR_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTA_PUPDR_PIN3_MASK);  // 0b00, no internal pull
}

// PF4, hand Sharp to ADC3 channel 14
void initGpioF4AsAnalog(void)
{
    volatile uint32_t * reg_pointer;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOF, ENABLE);

    reg_pointer = (volatile uint32_t *)PORTF_MODER_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTF_MODER_PIN4_MASK);
    *reg_pointer = *reg_pointer | PORTF_MODER_PIN4_ANALOG;             // 0b11, analog input
    reg_pointer = (volatile uint32_t *)PORTF_PUPDR_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTF_PUPDR_PIN4_MASK);  // 0b00, no internal pull
}

// PF5, lever wiper to ADC3 channel 15
void initGpioF5AsAnalog(void)
{
    volatile uint32_t * reg_pointer;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOF, ENABLE);

    reg_pointer = (volatile uint32_t *)PORTF_MODER_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTF_MODER_PIN5_MASK);
    *reg_pointer = *reg_pointer | PORTF_MODER_PIN5_ANALOG;             // 0b11, analog input
    reg_pointer = (volatile uint32_t *)PORTF_PUPDR_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTF_PUPDR_PIN5_MASK);  // 0b00, no internal pull
}

// PC8, clock START
void initGpioC8AsInput(void)
{
    volatile uint32_t * reg_pointer;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);

    reg_pointer = (volatile uint32_t *)PORTC_MODER_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTC_MODER_PIN8_MASK;   // 0b00, digital input
    reg_pointer = (volatile uint32_t *)PORTC_PUPDR_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTC_PUPDR_PIN8_MASK;
    *reg_pointer = *reg_pointer | PORTC_PUPDR_PIN8_PULLUP;  // 0b01, internal pull-up
}

// PC9, clock END
void initGpioC9AsInput(void)
{
    volatile uint32_t * reg_pointer;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);

    reg_pointer = (volatile uint32_t *)PORTC_MODER_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTC_MODER_PIN9_MASK;   // 0b00, digital input
    reg_pointer = (volatile uint32_t *)PORTC_PUPDR_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTC_PUPDR_PIN9_MASK;
    *reg_pointer = *reg_pointer | PORTC_PUPDR_PIN9_PULLUP;  // 0b01, internal pull-up
}

// read clock START
uint32_t readGpioC8(void)
{
    volatile uint32_t * reg_pointer;

    reg_pointer = (volatile uint32_t *)PORTC_IDR_REGISTER;
    if((*reg_pointer & PORTC_IDR_PIN8_MASK) != 0)  // HIGH = blocked
    {
        return 1;
    }
    else
    {
        return 0;
    }
}

// read clock END
uint32_t readGpioC9(void)
{
    volatile uint32_t * reg_pointer;

    reg_pointer = (volatile uint32_t *)PORTC_IDR_REGISTER;
    if((*reg_pointer & PORTC_IDR_PIN9_MASK) != 0)  // HIGH = blocked
    {
        return 1;
    }
    else
    {
        return 0;
    }
}

// digitalWrite(). write the selected output pins. shared between  LEDs and the motor direction pins
void writeGpioOutput(uint32_t port, uint32_t pinMask, uint32_t value)
{
    volatile uint32_t * reg_pointer;

    reg_pointer = (volatile uint32_t *)(port + GPIO_ODR_OFFSET);
    if(value == 0)
    {
        *reg_pointer = *reg_pointer & ~pinMask;  // selected pins LOW
    }
    else
    {
        *reg_pointer = *reg_pointer | pinMask;   // selected pins HIGH
    }
}


// PE9 (D6), fan PWM from Timer 1 channel 1
void initGpioE9AsFanOutput(void)
{
    volatile uint32_t * reg_pointer;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOE, ENABLE);

    reg_pointer = (volatile uint32_t *)PORTE_OTYPER_REGISTER;
    *reg_pointer = *reg_pointer | PORTE_OTYPER_PIN9_OPEN_DRAIN;  // open-drain, fan supplies pull-up
    reg_pointer = (volatile uint32_t *)PORTE_PUPDR_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTE_PUPDR_PIN9_MASK;        // 0b00, no internal pull
    reg_pointer = (volatile uint32_t *)PORTE_AFR2_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTE_AFR2_PIN9_MASK;
    *reg_pointer = *reg_pointer | PORTE_AFR2_PIN9_AF1;           // AF1, Timer 1 channel 1
    reg_pointer = (volatile uint32_t *)PORTE_MODER_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTE_MODER_PIN9_MASK;
    *reg_pointer = *reg_pointer | PORTE_MODER_PIN9_AF;           // 0b10, alternate function
}

// PD12, fan tachometer input
void initGpioD12AsFanTachInput(void)
{
    volatile uint32_t * reg_pointer;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOD, ENABLE);

    reg_pointer = (volatile uint32_t *)PORTD_MODER_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTD_MODER_PIN12_MASK;    // 0b00, digital input
    reg_pointer = (volatile uint32_t *)PORTD_PUPDR_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTD_PUPDR_PIN12_MASK;
    *reg_pointer = *reg_pointer | PORTD_PUPDR_PIN12_PULL_UP;  // 0b01, internal pull-up
}


// motor direction, PC12 = 1A and PD2 = 2A
void initGpioC12D2AsMotorOutputs(void)
{
    volatile uint32_t * reg_pointer;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOD, ENABLE);

    reg_pointer = (volatile uint32_t *)PORTC_ODR_REGISTER;   // PC12, motor driver 1A
    *reg_pointer = *reg_pointer & ~PORTC_ODR_PIN12_MASK;     // start LOW
    reg_pointer = (volatile uint32_t *)PORTC_MODER_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTC_MODER_PIN12_MASK;
    *reg_pointer = *reg_pointer | PORTC_MODER_PIN12_OUTPUT;  // 0b01, digital output
    reg_pointer = (volatile uint32_t *)PORTC_OTYPER_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTC_OTYPER_PIN12_MASK;  // 0b0, push-pull
    reg_pointer = (volatile uint32_t *)PORTC_PUPDR_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTC_PUPDR_PIN12_MASK;   // 0b00, no internal pull

    reg_pointer = (volatile uint32_t *)PORTD_ODR_REGISTER;   // PD2, motor driver 2A
    *reg_pointer = *reg_pointer & ~PORTD_ODR_PIN2_MASK;      // start LOW
    reg_pointer = (volatile uint32_t *)PORTD_MODER_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTD_MODER_PIN2_MASK;
    *reg_pointer = *reg_pointer | PORTD_MODER_PIN2_OUTPUT;   // 0b01, digital output
    reg_pointer = (volatile uint32_t *)PORTD_OTYPER_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTD_OTYPER_PIN2_MASK;   // 0b0, push-pull
    reg_pointer = (volatile uint32_t *)PORTD_PUPDR_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTD_PUPDR_PIN2_MASK;    // 0b00, no internal pull
}

// PF6, PWM to motor driver enable
void initGpioF6AsMotorPWM(void)
{
    volatile uint32_t * reg_pointer;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOF, ENABLE);

    reg_pointer = (volatile uint32_t *)PORTF_OTYPER_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTF_OTYPER_PIN6_MASK;  // 0b0, push-pull
    reg_pointer = (volatile uint32_t *)PORTF_PUPDR_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTF_PUPDR_PIN6_MASK;   // 0b00, no internal pull
    reg_pointer = (volatile uint32_t *)PORTF_AFR1_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTF_AFR1_PIN6_MASK;
    *reg_pointer = *reg_pointer | PORTF_AFR1_PIN6_AF3;      // AF3, Timer 10 channel 1
    reg_pointer = (volatile uint32_t *)PORTF_MODER_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTF_MODER_PIN6_MASK;
    *reg_pointer = *reg_pointer | PORTF_MODER_PIN6_AF;      // 0b10, alternate function
}

// PC12 to motor driver 1A
void writeGpioMotor1A(uint32_t value)
{
    writeGpioOutput(GPIOC_BASE_MORT, PORTC_ODR_PIN12_MASK, value);
}

// PD2 to motor driver 2A
void writeGpioMotor2A(uint32_t value)
{
    writeGpioOutput(GPIOD_BASE_MORT, PORTD_ODR_PIN2_MASK, value);
}

// 3 target LEDs on port E
void initGpioTargetLEDs(void)
{
    volatile uint32_t * reg_pointer;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOE, ENABLE);

    reg_pointer = (volatile uint32_t *)PORTE_ODR_REGISTER;               // top target LED, PE10
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTE_ODR_PIN10_MASK);     // start LOW
    reg_pointer = (volatile uint32_t *)PORTE_MODER_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTE_MODER_PIN10_MASK);
    *reg_pointer = *reg_pointer | PORTE_MODER_PIN10_OUTPUT;              // 0b01, digital output
    reg_pointer = (volatile uint32_t *)PORTE_OTYPER_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTE_OTYPER_PIN10_MASK);  // 0b0, push-pull
    reg_pointer = (volatile uint32_t *)PORTE_PUPDR_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTE_PUPDR_PIN10_MASK);   // 0b00, no internal pull

    reg_pointer = (volatile uint32_t *)PORTE_ODR_REGISTER;               // middle target LED, PE12
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTE_ODR_PIN12_MASK);     // start LOW
    reg_pointer = (volatile uint32_t *)PORTE_MODER_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTE_MODER_PIN12_MASK);
    *reg_pointer = *reg_pointer | PORTE_MODER_PIN12_OUTPUT;              // 0b01, digital output
    reg_pointer = (volatile uint32_t *)PORTE_OTYPER_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTE_OTYPER_PIN12_MASK);  // 0b0, push-pull
    reg_pointer = (volatile uint32_t *)PORTE_PUPDR_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTE_PUPDR_PIN12_MASK);   // 0b00, no internal pull

    reg_pointer = (volatile uint32_t *)PORTE_ODR_REGISTER;               // bottom target LED, PE14
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTE_ODR_PIN14_MASK);     // start LOW
    reg_pointer = (volatile uint32_t *)PORTE_MODER_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTE_MODER_PIN14_MASK);
    *reg_pointer = *reg_pointer | PORTE_MODER_PIN14_OUTPUT;              // 0b01, digital output
    reg_pointer = (volatile uint32_t *)PORTE_OTYPER_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTE_OTYPER_PIN14_MASK);  // 0b0, push-pull
    reg_pointer = (volatile uint32_t *)PORTE_PUPDR_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTE_PUPDR_PIN14_MASK);   // 0b00, no internal pull
}




// 10 air LEDs (across ports D, E and G)
void initGpioAirLEDs(void)
{
    volatile uint32_t * reg_pointer;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOD, ENABLE);
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOE, ENABLE);
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOG, ENABLE);

    reg_pointer = (volatile uint32_t *)PORTD_ODR_REGISTER;              // air LED1, PD4
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTD_ODR_PIN4_MASK);     // start LOW
    reg_pointer = (volatile uint32_t *)PORTD_MODER_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTD_MODER_PIN4_MASK);
    *reg_pointer = *reg_pointer | PORTD_MODER_PIN4_OUTPUT;              // 0b01, digital output
    reg_pointer = (volatile uint32_t *)PORTD_OTYPER_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTD_OTYPER_PIN4_MASK);  // 0b0, push-pull
    reg_pointer = (volatile uint32_t *)PORTD_PUPDR_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTD_PUPDR_PIN4_MASK);   // 0b00, no internal pull

    reg_pointer = (volatile uint32_t *)PORTD_ODR_REGISTER;              // air LED2, PD5
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTD_ODR_PIN5_MASK);     // start LOW
    reg_pointer = (volatile uint32_t *)PORTD_MODER_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTD_MODER_PIN5_MASK);
    *reg_pointer = *reg_pointer | PORTD_MODER_PIN5_OUTPUT;              // 0b01, digital output
    reg_pointer = (volatile uint32_t *)PORTD_OTYPER_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTD_OTYPER_PIN5_MASK);  // 0b0, push-pull
    reg_pointer = (volatile uint32_t *)PORTD_PUPDR_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTD_PUPDR_PIN5_MASK);   // 0b00, no internal pull

    reg_pointer = (volatile uint32_t *)PORTD_ODR_REGISTER;              // air LED3, PD6
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTD_ODR_PIN6_MASK);     // start LOW
    reg_pointer = (volatile uint32_t *)PORTD_MODER_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTD_MODER_PIN6_MASK);
    *reg_pointer = *reg_pointer | PORTD_MODER_PIN6_OUTPUT;              // 0b01, digital output
    reg_pointer = (volatile uint32_t *)PORTD_OTYPER_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTD_OTYPER_PIN6_MASK);  // 0b0, push-pull
    reg_pointer = (volatile uint32_t *)PORTD_PUPDR_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTD_PUPDR_PIN6_MASK);   // 0b00, no internal pull

    reg_pointer = (volatile uint32_t *)PORTD_ODR_REGISTER;              // air LED4, PD7
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTD_ODR_PIN7_MASK);     // start LOW
    reg_pointer = (volatile uint32_t *)PORTD_MODER_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTD_MODER_PIN7_MASK);
    *reg_pointer = *reg_pointer | PORTD_MODER_PIN7_OUTPUT;              // 0b01, digital output
    reg_pointer = (volatile uint32_t *)PORTD_OTYPER_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTD_OTYPER_PIN7_MASK);  // 0b0, push-pull
    reg_pointer = (volatile uint32_t *)PORTD_PUPDR_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTD_PUPDR_PIN7_MASK);   // 0b00, no internal pull

    reg_pointer = (volatile uint32_t *)PORTE_ODR_REGISTER;              // air LED5, PE3
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTE_ODR_PIN3_MASK);     // start LOW
    reg_pointer = (volatile uint32_t *)PORTE_MODER_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTE_MODER_PIN3_MASK);
    *reg_pointer = *reg_pointer | PORTE_MODER_PIN3_OUTPUT;              // 0b01, digital output
    reg_pointer = (volatile uint32_t *)PORTE_OTYPER_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTE_OTYPER_PIN3_MASK);  // 0b0, push-pull
    reg_pointer = (volatile uint32_t *)PORTE_PUPDR_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTE_PUPDR_PIN3_MASK);   // 0b00, no internal pull

    reg_pointer = (volatile uint32_t *)PORTE_ODR_REGISTER;              // air LED6, PE4
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTE_ODR_PIN4_MASK);     // start LOW
    reg_pointer = (volatile uint32_t *)PORTE_MODER_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTE_MODER_PIN4_MASK);
    *reg_pointer = *reg_pointer | PORTE_MODER_PIN4_OUTPUT;              // 0b01, digital output
    reg_pointer = (volatile uint32_t *)PORTE_OTYPER_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTE_OTYPER_PIN4_MASK);  // 0b0, push-pull
    reg_pointer = (volatile uint32_t *)PORTE_PUPDR_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTE_PUPDR_PIN4_MASK);   // 0b00, no internal pull

    reg_pointer = (volatile uint32_t *)PORTE_ODR_REGISTER;              // air LED7, PE2
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTE_ODR_PIN2_MASK);     // start LOW
    reg_pointer = (volatile uint32_t *)PORTE_MODER_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTE_MODER_PIN2_MASK);
    *reg_pointer = *reg_pointer | PORTE_MODER_PIN2_OUTPUT;              // 0b01, digital output
    reg_pointer = (volatile uint32_t *)PORTE_OTYPER_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTE_OTYPER_PIN2_MASK);  // 0b0, push-pull
    reg_pointer = (volatile uint32_t *)PORTE_PUPDR_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTE_PUPDR_PIN2_MASK);   // 0b00, no internal pull

    reg_pointer = (volatile uint32_t *)PORTG_ODR_REGISTER;              // air LED8, PG3
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTG_ODR_PIN3_MASK);     // start LOW
    reg_pointer = (volatile uint32_t *)PORTG_MODER_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTG_MODER_PIN3_MASK);
    *reg_pointer = *reg_pointer | PORTG_MODER_PIN3_OUTPUT;              // 0b01, digital output
    reg_pointer = (volatile uint32_t *)PORTG_OTYPER_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTG_OTYPER_PIN3_MASK);  // 0b0, push-pull
    reg_pointer = (volatile uint32_t *)PORTG_PUPDR_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTG_PUPDR_PIN3_MASK);   // 0b00, no internal pull

    reg_pointer = (volatile uint32_t *)PORTG_ODR_REGISTER;              // air LED9, PG2
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTG_ODR_PIN2_MASK);     // start LOW
    reg_pointer = (volatile uint32_t *)PORTG_MODER_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTG_MODER_PIN2_MASK);
    *reg_pointer = *reg_pointer | PORTG_MODER_PIN2_OUTPUT;              // 0b01, digital output
    reg_pointer = (volatile uint32_t *)PORTG_OTYPER_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTG_OTYPER_PIN2_MASK);  // 0b0, push-pull
    reg_pointer = (volatile uint32_t *)PORTG_PUPDR_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTG_PUPDR_PIN2_MASK);   // 0b00, no internal pull

    reg_pointer = (volatile uint32_t *)PORTD_ODR_REGISTER;              // air LED10, PD3
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTD_ODR_PIN3_MASK);     // start LOW
    reg_pointer = (volatile uint32_t *)PORTD_MODER_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTD_MODER_PIN3_MASK);
    *reg_pointer = *reg_pointer | PORTD_MODER_PIN3_OUTPUT;              // 0b01, digital output
    reg_pointer = (volatile uint32_t *)PORTD_OTYPER_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTD_OTYPER_PIN3_MASK);  // 0b0, push-pull
    reg_pointer = (volatile uint32_t *)PORTD_PUPDR_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTD_PUPDR_PIN3_MASK);   // 0b00, no internal pull
}
