#include "config_output.h"
#include "stm32f446xx_timer_mort.h"
#include "stm32f446xx_rcc_mort.h"

// REGISTER ADDRESS
// Timer 2, microsecond counter
#define TIMER2_BASE_ADDRESS ((uint32_t)0x40000000)
#define TIMER2_CR1_REGISTER (TIMER2_BASE_ADDRESS + 0x00)  // control register 1
#define TIMER2_PSC_REGISTER (TIMER2_BASE_ADDRESS + 0x28)  // prescaler
#define TIMER2_ARR_REGISTER (TIMER2_BASE_ADDRESS + 0x2C)  // auto-reload
#define TIMER2_EGR_REGISTER (TIMER2_BASE_ADDRESS + 0x14)  // event generation
#define TIMER2_SR_REGISTER  (TIMER2_BASE_ADDRESS + 0x10)  // status flags
#define TIMER2_CNT_REGISTER (TIMER2_BASE_ADDRESS + 0x24)  // counter value

// Timer 1 channel 1, fan PWM on PE9
#define TIMER1_BASE_ADDRESS   ((uint32_t)0x40010000)
#define TIMER1_CR1_REGISTER   (TIMER1_BASE_ADDRESS + 0x00)  // control register 1
#define TIMER1_DIER_REGISTER  (TIMER1_BASE_ADDRESS + 0x0C)  // interrupt enable
#define TIMER1_CCER_REGISTER  (TIMER1_BASE_ADDRESS + 0x20)  // capture/compare output enable
#define TIMER1_BDTR_REGISTER  (TIMER1_BASE_ADDRESS + 0x44)  // break and dead-time control
#define TIMER1_PSC_REGISTER   (TIMER1_BASE_ADDRESS + 0x28)  // prescaler
#define TIMER1_ARR_REGISTER   (TIMER1_BASE_ADDRESS + 0x2C)  // auto-reload
#define TIMER1_RCR_REGISTER   (TIMER1_BASE_ADDRESS + 0x30)  // repetition counter
#define TIMER1_CCR1_REGISTER  (TIMER1_BASE_ADDRESS + 0x34)  // channel 1 compare value
#define TIMER1_CCMR1_REGISTER (TIMER1_BASE_ADDRESS + 0x18)  // capture/compare mode register 1
#define TIMER1_EGR_REGISTER   (TIMER1_BASE_ADDRESS + 0x14)  // event generation
#define TIMER1_SR_REGISTER    (TIMER1_BASE_ADDRESS + 0x10)  // status flags

// Timer 10 channel 1, motor enable PWM on PF6
#define TIMER10_BASE_ADDRESS   ((uint32_t)0x40014400)
#define TIMER10_CR1_REGISTER   (TIMER10_BASE_ADDRESS + 0x00)  // control register 1
#define TIMER10_DIER_REGISTER  (TIMER10_BASE_ADDRESS + 0x0C)  // interrupt enable
#define TIMER10_CCER_REGISTER  (TIMER10_BASE_ADDRESS + 0x20)  // capture/compare output enable
#define TIMER10_PSC_REGISTER   (TIMER10_BASE_ADDRESS + 0x28)  // prescaler
#define TIMER10_ARR_REGISTER   (TIMER10_BASE_ADDRESS + 0x2C)  // auto-reload
#define TIMER10_CCR1_REGISTER  (TIMER10_BASE_ADDRESS + 0x34)  // channel 1 compare value
#define TIMER10_CCMR1_REGISTER (TIMER10_BASE_ADDRESS + 0x18)  // capture/compare mode register 1
#define TIMER10_EGR_REGISTER   (TIMER10_BASE_ADDRESS + 0x14)  // event generation
#define TIMER10_SR_REGISTER    (TIMER10_BASE_ADDRESS + 0x10)  // status flags

// FLAGS
// shared timer flags
#define TIMER_CR1_COUNTER_ENABLE  ((uint32_t)1)  // bit 0 = 0b1, start counting
#define TIMER_EGR_UPDATE_GENERATE ((uint32_t)1)  // bit 0 = 0b1, load buffered settings and restart counter

// Timer 1, fan
#define TIMER1_CCMR1_CH1_PWM1          ((uint32_t)0x60)    // bits 6:4 = 0b110, PWM mode 1
#define TIMER1_CCMR1_CH1_PRELOAD       ((uint32_t)0x8)     // bit 3 = 0b1, buffer channel 1 duty until update
#define TIMER1_CCER_CH1_ENABLE         ((uint32_t)0x1)     // bit 0 = 0b1, enable channel 1 output
#define TIMER1_BDTR_MAIN_OUTPUT_ENABLE ((uint32_t)0x8000)  // bit 15 = 0b1, enable main output

// Timer 10, motor
#define TIMER10_CCMR1_CH1_PWM1    ((uint32_t)0x60)  // bits 6:4 = 0b110, PWM mode 1
#define TIMER10_CCMR1_CH1_PRELOAD ((uint32_t)0x08)  // bit 3 = 0b1, buffer channel 1 duty until update
#define TIMER10_CCER_CH1_ENABLE   ((uint32_t)0x01)  // bit 0 = 0b1, enable channel 1 output

// start Timer 2 at 1 tick per us
void initTimer2(void)
{
    volatile uint32_t * reg_pointer;
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);     // enable Timer 2 clock

    reg_pointer = (volatile uint32_t *)TIMER2_CR1_REGISTER;
    *reg_pointer = 0;                                        // stop counter for setup

    reg_pointer = (volatile uint32_t *)TIMER2_PSC_REGISTER;
    *reg_pointer = 89;                                       // 90 MHz / (89 + 1) = 1 MHz, 1 tick per us
    reg_pointer = (volatile uint32_t *)TIMER2_ARR_REGISTER;
    *reg_pointer = (uint32_t)0xFFFFFFFF;                     // 32-bit max, wraps to 0 about every 71.6 min

    reg_pointer = (volatile uint32_t *)TIMER2_EGR_REGISTER;
    *reg_pointer = TIMER_EGR_UPDATE_GENERATE;                // apply prescaler and reset count
    reg_pointer = (volatile uint32_t *)TIMER2_SR_REGISTER;
    *reg_pointer = 0;                                        // clear flags from setup
    reg_pointer = (volatile uint32_t *)TIMER2_CR1_REGISTER;
    *reg_pointer = *reg_pointer | TIMER_CR1_COUNTER_ENABLE;  // start counting
}

// read the Timer 2 count in us
uint32_t readTimer2(void)
{
    volatile uint32_t * reg_pointer;

    reg_pointer = (volatile uint32_t *)TIMER2_CNT_REGISTER;
    return *reg_pointer;  // current count in us
}

// wait for the requested time in us
void delayMicroseconds(uint32_t duration)
{
    uint32_t startTime;

    startTime = readTimer2();                     // count at start of delay
    while((readTimer2() - startTime) < duration)  // elapsed us since start
    {
    }
}

// set up 25 kHz fan PWM on PE9, start at 0% duty
void initTimer1FanPWM(void)
{
    volatile uint32_t * reg_pointer;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);     // enable Timer 1 clock

    reg_pointer = (volatile uint32_t *)TIMER1_CR1_REGISTER;
    *reg_pointer = 0;                                        // stop counter for setup
    reg_pointer = (volatile uint32_t *)TIMER1_DIER_REGISTER;
    *reg_pointer = 0;                                        // timer interrupts off
    reg_pointer = (volatile uint32_t *)TIMER1_CCER_REGISTER;
    *reg_pointer = 0;                                        // channel outputs off
    reg_pointer = (volatile uint32_t *)TIMER1_BDTR_REGISTER;
    *reg_pointer = 0;                                        // main output off during setup

    reg_pointer = (volatile uint32_t *)TIMER1_PSC_REGISTER;
    *reg_pointer = 0;                                        // prescaler = 0, count at 180 MHz
    reg_pointer = (volatile uint32_t *)TIMER1_ARR_REGISTER;
    *reg_pointer = FAN_PWM_PERIOD_COUNTS - 1;                // 180 MHz / 7200 counts = 25 kHz, ARR = 7199
    reg_pointer = (volatile uint32_t *)TIMER1_RCR_REGISTER;
    *reg_pointer = 0;                                        // update every PWM period

    reg_pointer = (volatile uint32_t *)TIMER1_CCR1_REGISTER;
    *reg_pointer = 0;                                        // 0 counts HIGH, fan starts at 0% duty
    reg_pointer = (volatile uint32_t *)TIMER1_CCMR1_REGISTER;
    *reg_pointer = TIMER1_CCMR1_CH1_PWM1;                    // PWM mode 1, HIGH while count < CCR1
    *reg_pointer = *reg_pointer | TIMER1_CCMR1_CH1_PRELOAD;  // apply new duty on the next update

    reg_pointer = (volatile uint32_t *)TIMER1_EGR_REGISTER;
    *reg_pointer = TIMER_EGR_UPDATE_GENERATE;                // load initial settings
    reg_pointer = (volatile uint32_t *)TIMER1_SR_REGISTER;
    *reg_pointer = 0;                                        // clear flags from setup
    reg_pointer = (volatile uint32_t *)TIMER1_CCER_REGISTER;
    *reg_pointer = TIMER1_CCER_CH1_ENABLE;                   // enable channel 1 output
    reg_pointer = (volatile uint32_t *)TIMER1_BDTR_REGISTER;
    *reg_pointer = TIMER1_BDTR_MAIN_OUTPUT_ENABLE;           // enable Timer 1 main output
    reg_pointer = (volatile uint32_t *)TIMER1_CR1_REGISTER;
    *reg_pointer = TIMER_CR1_COUNTER_ENABLE;                 // start fan PWM
}

// set fan duty, 0 to 1000 for 0% to 100%
void writeTimer1FanDuty(uint32_t duty)
{
    volatile uint32_t * reg_pointer;

    if(duty > FAN_DUTY_SCALE)
    {
        duty = FAN_DUTY_SCALE;                                     // cap at 100% duty
    }

    reg_pointer = (volatile uint32_t *)TIMER1_CCR1_REGISTER;
    *reg_pointer = duty * FAN_PWM_PERIOD_COUNTS / FAN_DUTY_SCALE;  // HIGH counts = duty x 7200 / 1000
}

// set up 30 kHz motor enable PWM on PF6, start at 0% duty
void initTimer10MotorPWM(void)
{
    volatile uint32_t * reg_pointer;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM10, ENABLE);        // enable Timer 10 clock

    reg_pointer = (volatile uint32_t *)TIMER10_CR1_REGISTER;
    *reg_pointer = 0;                                            // stop counter for setup
    reg_pointer = (volatile uint32_t *)TIMER10_DIER_REGISTER;
    *reg_pointer = 0;                                            // timer interrupts off
    reg_pointer = (volatile uint32_t *)TIMER10_CCER_REGISTER;
    *reg_pointer = 0;                                            // channel output off

    reg_pointer = (volatile uint32_t *)TIMER10_PSC_REGISTER;
    *reg_pointer = MOTOR_TIMER_CLOCK_HZ / MOTOR_COUNTER_HZ - 1;  // 180 MHz / 180 MHz - 1 = 0, full timer clock
    reg_pointer = (volatile uint32_t *)TIMER10_ARR_REGISTER;
    *reg_pointer = MOTOR_PERIOD_COUNTS - 1;                      // 180 MHz / 6000 counts = 30 kHz, ARR = 5999

    reg_pointer = (volatile uint32_t *)TIMER10_CCR1_REGISTER;
    *reg_pointer = 0;                                            // 0 counts HIGH, motor starts at 0% duty
    reg_pointer = (volatile uint32_t *)TIMER10_CCMR1_REGISTER;
    *reg_pointer = TIMER10_CCMR1_CH1_PWM1;                       // PWM mode 1, HIGH while count < CCR1
    *reg_pointer = *reg_pointer | TIMER10_CCMR1_CH1_PRELOAD;     // buffer duty until update

    reg_pointer = (volatile uint32_t *)TIMER10_EGR_REGISTER;
    *reg_pointer = TIMER_EGR_UPDATE_GENERATE;                    // load initial settings
    reg_pointer = (volatile uint32_t *)TIMER10_SR_REGISTER;
    *reg_pointer = 0;                                            // clear flags from setup
    reg_pointer = (volatile uint32_t *)TIMER10_CCER_REGISTER;
    *reg_pointer = TIMER10_CCER_CH1_ENABLE;                      // enable channel 1 output
    reg_pointer = (volatile uint32_t *)TIMER10_CR1_REGISTER;
    *reg_pointer = TIMER_CR1_COUNTER_ENABLE;                     // start motor PWM
}

// set motor duty, 0 to 1000 for 0% to 100%
void writeTimer10MotorDuty(uint32_t duty)
{
    volatile uint32_t * reg_pointer;

    if(duty > MOTOR_DUTY_SCALE)
    {
        duty = MOTOR_DUTY_SCALE;                                   // cap at 100% duty
    }

    reg_pointer = (volatile uint32_t *)TIMER10_CCR1_REGISTER;
    *reg_pointer = duty * MOTOR_PERIOD_COUNTS / MOTOR_DUTY_SCALE;  // HIGH counts = duty x 6000 / 1000
    reg_pointer = (volatile uint32_t *)TIMER10_EGR_REGISTER;
    *reg_pointer = TIMER_EGR_UPDATE_GENERATE;                      // apply duty now, including 0 before a direction change
}
