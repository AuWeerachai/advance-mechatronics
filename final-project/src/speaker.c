// speaker header and rcc clock helpers
#include "speaker.h"
#include "stm32f446xx_rcc_mort.h"

// Timer 3 registers (RM0390).
#define TIMER3_CR1   (*(volatile uint32_t *)0x40000400)
#define TIMER3_EGR   (*(volatile uint32_t *)0x40000414)
#define TIMER3_CCMR1 (*(volatile uint32_t *)0x40000418)
#define TIMER3_CCER  (*(volatile uint32_t *)0x40000420)
#define TIMER3_PSC   (*(volatile uint32_t *)0x40000428)
#define TIMER3_ARR   (*(volatile uint32_t *)0x4000042C)
#define TIMER3_CCR1  (*(volatile uint32_t *)0x40000434)

// Port C registers.
#define PORTC_MODER  (*(volatile uint32_t *)0x40020800)
#define PORTC_AFRL   (*(volatile uint32_t *)0x40020820)

// set up timer 3 pwm on pc6 for the speaker
void initSpeaker(void)
{
    // turn on timer 3 and port c clocks
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);

    // Timer 3: 90 MHz / (89 + 1) = 1 MHz counter, so ARR + 1 = 1,000,000 / frequency.
    TIMER3_PSC = 89;
    // placeholder period, playTone sets the real one
    TIMER3_ARR = 999;
    TIMER3_CCR1 = 0;       // Output LOW (silent).
    TIMER3_CCMR1 = 0x68;   // Channel 1 PWM mode 1, with preload.
    TIMER3_CCER = 0x1;     // Enable channel 1 output.
    TIMER3_EGR = 0x1;      // Load the settings.
    TIMER3_CR1 = 0x81;     // Buffered ARR, start counting.

    // PC6: alternate function 2 (TIM3_CH1).
    PORTC_AFRL = (PORTC_AFRL & ~((uint32_t)0xF << 24)) | (0x2 << 24);
    // pc6 to alternate function mode
    PORTC_MODER = (PORTC_MODER & ~((uint32_t)0x3 << 12)) | (0x2 << 12);
}

// play a square wave at this frequency
void playTone(uint32_t frequency)
{
    // too low to fit the timer
    if(frequency < 16)
    {
        TIMER3_CCR1 = 0; // Silent. (Below 16 Hz the period would not fit 16 bits.)
        // done
        return;
    }
    // set the period for this pitch
    TIMER3_ARR = 1000000 / frequency - 1;
    TIMER3_CCR1 = 1000000 / frequency / 2; // 50% duty.
}

// mute the speaker
void stopSpeaker(void)
{
    // 0 duty = silent
    TIMER3_CCR1 = 0;
}
