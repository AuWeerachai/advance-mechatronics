#include "speaker.h"
#include "stm32f446xx_rcc_mort.h"

// register addresses 
#define TIMER3_CR1   (*(volatile uint32_t *)0x40000400)
#define TIMER3_EGR   (*(volatile uint32_t *)0x40000414)
#define TIMER3_CCMR1 (*(volatile uint32_t *)0x40000418)
#define TIMER3_CCER  (*(volatile uint32_t *)0x40000420)
#define TIMER3_PSC   (*(volatile uint32_t *)0x40000428)
#define TIMER3_ARR   (*(volatile uint32_t *)0x4000042C)
#define TIMER3_CCR1  (*(volatile uint32_t *)0x40000434)

#define PORTC_MODER  (*(volatile uint32_t *)0x40020800)
#define PORTC_AFRL   (*(volatile uint32_t *)0x40020820)


// connect Timer 3 channel 1 to the speaker on PC6 and start silent
void initSpeaker(void)
{
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);

    TIMER3_PSC = 89;                                                     // 90 MHz / (89 + 1) = 1 MHz, one count per us
    TIMER3_ARR = 999;                                                    // initial period of 1000 counts
    TIMER3_CCR1 = 0;                                                     // 0% duty, speaker silent
    TIMER3_CCMR1 = 0x68;                                                 // PWM mode 1, load the new compare value on update
    TIMER3_CCER = 0x1;                                                   // enable channel 1 output
    TIMER3_EGR = 0x1;                                                    // apply the prescaler and compare value now
    TIMER3_CR1 = 0x81;                                                   // buffer the period and start counting

    PORTC_AFRL = (PORTC_AFRL & ~((uint32_t)0xF << 24)) | (0x2 << 24);    // PC6 AF2 selects Timer 3 channel 1
    PORTC_MODER = (PORTC_MODER & ~((uint32_t)0x3 << 12)) | (0x2 << 12);  // PC6 mode 0b10 connects the timer to the pin
}

// set the speaker pitch in Hz with a square wave
void playTone(uint32_t frequency)
{
    if(frequency < 16)                      // # IF the requested pitch is below 16 Hz
    {
        TIMER3_CCR1 = 0;                    // mute (0 Hz is a rest)
        return;
    }

    TIMER3_ARR = 1000000 / frequency - 1;   // set the wave period in 1 us counts
    TIMER3_CCR1 = 1000000 / frequency / 2;  // hold HIGH for half the period
}

// mute the speaker by setting the HIGH time to zero
void stopSpeaker(void)
{
    TIMER3_CCR1 = 0;
}
