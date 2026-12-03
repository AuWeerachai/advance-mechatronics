#include "stm32f446xx_interruptcontroller_mort.h"
#include "stm32f446xx_rcc_mort.h"
#include "stm32f446xx_timer_mort.h"

// REGISTER ADDRESS
#define PORTC_MODER_REGISTER      (GPIOC_BASE_MORT + 0x00)  // port C mode
#define PORTC_PUPDR_REGISTER      (GPIOC_BASE_MORT + 0x0C)  // port C pull-up / pull-down
#define PORTC_IDR_REGISTER        (GPIOC_BASE_MORT + 0x10)  // port C input data
#define PORTD_IDR_REGISTER        (GPIOD_BASE_MORT + 0x10)  // port D input data
#define SYSCFG_EXTICR3_REGISTER   (SYSCFG_BASE_MORT + 0x10)  // port selection for EXTI lines 8-11
#define SYSCFG_EXTICR4_REGISTER   (SYSCFG_BASE_MORT + 0x14)  // port selection for EXTI lines 12-15
#define EXTI_IMR_REGISTER         (EXTI_BASE_MORT + 0x00)  // interrupt mask
#define EXTI_RTSR_REGISTER        (EXTI_BASE_MORT + 0x08)  // rising edge trigger
#define EXTI_FTSR_REGISTER        (EXTI_BASE_MORT + 0x0C)  // falling edge trigger
#define EXTI_PR_REGISTER          (EXTI_BASE_MORT + 0x14)  // pending flags
#define NVIC_ISER1_REGISTER       ((uint32_t)0xE000E104)  // CPU interrupt set-enable register 1

// FLAGS
// PC10, motor encoder A
#define PORTC_MODER_PIN10_MASK         0x00300000  // bits 21:20, clear to 0b00 for input
#define PORTC_PUPDR_PIN10_MASK         0x00300000  // bits 21:20, clear to 0b00 for no pull
#define PORTC_IDR_ENCODER_A_MASK       0x0400      // bit 10, read A
#define SYSCFG_EXTICR3_LINE10_MASK     0x0F00      // bits 11:8, port selection for line 10
#define SYSCFG_EXTICR3_LINE10_PORTC    0x0200      // bits 11:8 = 0b0010, port C

// PC11, motor encoder B
#define PORTC_MODER_PIN11_MASK         0x00C00000  // bits 23:22, clear to 0b00 for input
#define PORTC_PUPDR_PIN11_MASK         0x00C00000  // bits 23:22, clear to 0b00 for no pull
#define PORTC_IDR_ENCODER_B_MASK       0x0800      // bit 11, read B
#define SYSCFG_EXTICR3_LINE11_MASK     0xF000      // bits 15:12, port selection for line 11
#define SYSCFG_EXTICR3_LINE11_PORTC    0x2000      // bits 15:12 = 0b0010, port C

// both encoder interrupt lines
#define EXTI_ENCODER_LINES_10_11_MASK  0x0C00      // bits 11:10 = 0b11, select B and A

// fan tach, PD12 on EXTI line 12
#define PORTD_IDR_PIN12_MASK           0x1000     // bit 12, tach pin level
#define EXTI_IMR_LINE12_ENABLE         0x1000     // bit 12 = 0b1, enable line 12
#define SYSCFG_EXTICR4_LINE12_PORT_MASK 0x0F      // bits 3:0, line 12 port mask
#define SYSCFG_EXTICR4_LINE12_PORTD    0x03       // bits 3:0 = 0b0011, select port D
#define EXTI_RTSR_LINE12_ENABLE        0x1000     // bit 12 = 0b1, rising edge
#define EXTI_FTSR_LINE12_MASK          0x1000     // clear bit 12 to 0b0, skip falling edge
#define EXTI_PR_LINE12_FLAG_MASK       0x1000     // write 0b1 to bit 12 to clear pending flag

// shared CPU interrupt for encoder and tach
#define NVIC_ISER1_EXTI15_10_ENABLE 0x0100        // bit 8 = 0b1, enable IRQ 40 for EXTI lines 10-15

// fan tach timing
#define TACH_CONFIRM_US       3          // recheck pin after 3 us
#define TACH_MIN_PERIOD_US    4000       // 4 ms per pulse at 7500 RPM, 2 pulses per rev
#define TACH_MAX_PERIOD_US    250000     // gap over 250 ms, start a fresh average
#define TACH_PERIOD_SAMPLES   4          // average up to 4 periods

// motor encoder
static volatile int32_t encoderCount;  // forward steps minus reverse steps
static uint32_t previousPins;          // last A/B reading, used to tell direction

// fan tach
static volatile uint16_t fanTachPulses;               // pulse count, wraps from 65535 to 0
static volatile uint32_t fanTachVersion;              // update counter, odd = writing, even = done
static volatile uint32_t fanTachLastEdge;             // last edge used for timing, in us
static volatile uint32_t fanTachPeriodSum;            // sum of saved periods, in us
static volatile uint32_t fanTachPeriodCount;          // how many periods in the sum, up to 4
static uint32_t fanTachPeriods[TACH_PERIOD_SAMPLES];  // time between pulses for each saved period
static uint32_t fanTachPeriodIndex;                   // next slot to write, 0 to 3
static uint32_t fanTachHasEdge;                       // 1 after the first edge used for timing


// read PC10 and PC11 (motor encoder A & B) together, A in bit 0 and B in bit 1
uint32_t readMotorEncoderPins(void)
{
    volatile uint32_t * reg_pointer;
    uint32_t portValue;
    uint32_t pins = 0;

    reg_pointer = (volatile uint32_t *)PORTC_IDR_REGISTER;
    portValue = *reg_pointer;  // one port read for both A and B

    if((portValue & PORTC_IDR_ENCODER_A_MASK) != 0)
    {
        pins = 1;              // PC10 HIGH, A = bit 0
    }
    if((portValue & PORTC_IDR_ENCODER_B_MASK) != 0)
    {
        pins = pins + 2;       // PC11 HIGH, B = bit 1
    }
    return pins;
}

// add one count for a forward A/B step, subtract one for reverse
static void updateEncoderCount(uint32_t pins)
{
    if((previousPins == 0 && pins == 1) ||       // 0b00 -> 0b01
       (previousPins == 1 && pins == 3) ||       // 0b01 -> 0b11
       (previousPins == 3 && pins == 2) ||       // 0b11 -> 0b10
       (previousPins == 2 && pins == 0))         // 0b10 -> 0b00
    {
        encoderCount = encoderCount + 1;         // one step forward
    }
    else if((previousPins == 0 && pins == 2) ||  // 0b00 -> 0b10
            (previousPins == 2 && pins == 3) ||  // 0b10 -> 0b11
            (previousPins == 3 && pins == 1) ||  // 0b11 -> 0b01
            (previousPins == 1 && pins == 0))    // 0b01 -> 0b00
    {
        encoderCount = encoderCount - 1;         // one step back
    }

    previousPins = pins;                         // save A/B even if both bits changed and the step was skipped
}

// set up PC10 and PC11 (motor encoder A & B) to interrupt on both edges, start count at 0
void initMotorEncoder(void)
{
    volatile uint32_t * reg_pointer;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);                      // clock for PC10 and PC11
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_SYSCFG, ENABLE);                     // clock for EXTI port selection

    reg_pointer = (volatile uint32_t *)EXTI_IMR_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)EXTI_ENCODER_LINES_10_11_MASK);  // mask both encoder lines during setup

    reg_pointer = (volatile uint32_t *)PORTC_MODER_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTC_MODER_PIN10_MASK);         // 0b00, digital input
    reg_pointer = (volatile uint32_t *)PORTC_PUPDR_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTC_PUPDR_PIN10_MASK);         // 0b00, no pull
    reg_pointer = (volatile uint32_t *)SYSCFG_EXTICR3_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)SYSCFG_EXTICR3_LINE10_MASK);     // clear old port for line 10
    *reg_pointer = *reg_pointer | SYSCFG_EXTICR3_LINE10_PORTC;                 // select port C for line 10

    reg_pointer = (volatile uint32_t *)PORTC_MODER_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTC_MODER_PIN11_MASK);         // 0b00, digital input
    reg_pointer = (volatile uint32_t *)PORTC_PUPDR_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)PORTC_PUPDR_PIN11_MASK);         // 0b00, no pull
    reg_pointer = (volatile uint32_t *)SYSCFG_EXTICR3_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)SYSCFG_EXTICR3_LINE11_MASK);     // clear old port for line 11
    *reg_pointer = *reg_pointer | SYSCFG_EXTICR3_LINE11_PORTC;                 // select port C for line 11

    reg_pointer = (volatile uint32_t *)EXTI_RTSR_REGISTER;
    *reg_pointer = *reg_pointer | EXTI_ENCODER_LINES_10_11_MASK;               // LOW to HIGH
    reg_pointer = (volatile uint32_t *)EXTI_FTSR_REGISTER;
    *reg_pointer = *reg_pointer | EXTI_ENCODER_LINES_10_11_MASK;               // HIGH to LOW

    reg_pointer = (volatile uint32_t *)EXTI_PR_REGISTER;
    *reg_pointer = EXTI_ENCODER_LINES_10_11_MASK;                              // write 1 to clear each flag
    encoderCount = 0;
    previousPins = readMotorEncoderPins();                                     // first edge compared with these levels

    reg_pointer = (volatile uint32_t *)EXTI_IMR_REGISTER;
    *reg_pointer = *reg_pointer | EXTI_ENCODER_LINES_10_11_MASK;               // unmask lines 10 and 11
    reg_pointer = (volatile uint32_t *)NVIC_ISER1_REGISTER;
    *reg_pointer = NVIC_ISER1_EXTI15_10_ENABLE;                                // enable shared handler
}

// get current motor encoder count
int32_t readMotorEncoder(void)
{
    return encoderCount;
}


// reset fan tach readings, enable rising-edge interrupt on PD12
void initFanTachInterrupt(void)
{
    volatile uint32_t * reg_pointer;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_SYSCFG, ENABLE);

    reg_pointer = (volatile uint32_t *)EXTI_IMR_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)EXTI_IMR_LINE12_ENABLE);           // mask tach line during setup

    fanTachPulses = 0;
    fanTachVersion = 0;
    fanTachLastEdge = 0;
    fanTachPeriodSum = 0;
    fanTachPeriodCount = 0;
    fanTachPeriodIndex = 0;
    fanTachHasEdge = 0;

    reg_pointer = (volatile uint32_t *)SYSCFG_EXTICR4_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)SYSCFG_EXTICR4_LINE12_PORT_MASK);  // clear old port for line 12
    *reg_pointer = *reg_pointer | SYSCFG_EXTICR4_LINE12_PORTD;                   // select port D for line 12

    reg_pointer = (volatile uint32_t *)EXTI_RTSR_REGISTER;
    *reg_pointer = *reg_pointer | EXTI_RTSR_LINE12_ENABLE;                       // rising edge on
    reg_pointer = (volatile uint32_t *)EXTI_FTSR_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)EXTI_FTSR_LINE12_MASK);            // falling edge off

    reg_pointer = (volatile uint32_t *)EXTI_PR_REGISTER;
    *reg_pointer = EXTI_PR_LINE12_FLAG_MASK;                                     // write 1 to clear line 12
    reg_pointer = (volatile uint32_t *)EXTI_IMR_REGISTER;
    *reg_pointer = *reg_pointer | EXTI_IMR_LINE12_ENABLE;                        // unmask line 12
    reg_pointer = (volatile uint32_t *)NVIC_ISER1_REGISTER;
    *reg_pointer = NVIC_ISER1_EXTI15_10_ENABLE;                                  // enable shared handler
}

// get fan tach pulse count
uint32_t readFanTachPulses(void)
{
    return fanTachPulses;
}

// get average time between fan pulses in us, 0 if missing or stale
uint32_t readFanTachPeriodUs(void)
{
    uint32_t version;
    uint32_t sum;
    uint32_t count;
    uint32_t lastEdge;

    do
    {
        version = fanTachVersion;                                                              // save update counter before copying
        sum = fanTachPeriodSum;                                                                // total time of saved periods, in us
        count = fanTachPeriodCount;                                                            // number of periods in that total
        lastEdge = fanTachLastEdge;                                                            // time of last accepted edge, in us
    } while((version & 1) != 0 || version != fanTachVersion);                                  // odd at start or changed during copy, read again

    if(count == 0 || readTimer2() - lastEdge > TACH_MAX_PERIOD_US)
    {
        return 0;                                                                              // no period yet or last pulse too old
    }
    return sum / count;                                                                        // average time between pulses in us
}

// handle motor encoder edges and fan tach pulses on the same interrupt
void EXTI15_10_IRQHandler(void)
{
    uint32_t pending;
    uint32_t enabled;
    volatile uint32_t * reg_pointer;

    reg_pointer = (volatile uint32_t *)EXTI_PR_REGISTER;
    pending = *reg_pointer;                                                                    // which lines saw an edge
    reg_pointer = (volatile uint32_t *)EXTI_IMR_REGISTER;
    enabled = *reg_pointer;                                                                    // which lines can interrupt

    uint32_t encoderFlags = pending & enabled & EXTI_ENCODER_LINES_10_11_MASK;                 // PC10 and PC11 encoder flags
    if(encoderFlags != 0)
    {
        reg_pointer = (volatile uint32_t *)EXTI_PR_REGISTER;
        *reg_pointer = encoderFlags;                                                           // clear the encoder flags we just read
        updateEncoderCount(readMotorEncoderPins());                                            // check A/B for a forward or reverse step
    }

    if((pending & enabled & EXTI_PR_LINE12_FLAG_MASK) != 0)                                    // line 12 pending and enabled
    {
        reg_pointer = (volatile uint32_t *)EXTI_PR_REGISTER;
        *reg_pointer = EXTI_PR_LINE12_FLAG_MASK;                                               // write 1 to clear line 12

        uint32_t edgeTime = readTimer2();
        while(readTimer2() - edgeTime < TACH_CONFIRM_US)                                       // wait 3 us before reading PD12 again
        {
        }
        reg_pointer = (volatile uint32_t *)PORTD_IDR_REGISTER;
        if((*reg_pointer & PORTD_IDR_PIN12_MASK) == 0)
        {
            return;                                                                            // PD12 already LOW, skip pulse
        }

        fanTachPulses = (uint16_t)(fanTachPulses + 1);                                         // pulse passed the pin check
        uint32_t now = readTimer2();                                                           // current time in us
        uint32_t period = now - fanTachLastEdge;                                               // time since last accepted edge

        if(fanTachHasEdge == 0 || period >= TACH_MIN_PERIOD_US)                                // first edge or gap of at least 4 ms
        {
            fanTachVersion = fanTachVersion + 1;                                               // odd, updating the average

            if(fanTachHasEdge != 0 && period <= TACH_MAX_PERIOD_US)                            // previous edge within 250 ms
            {
                if(fanTachPeriodCount == TACH_PERIOD_SAMPLES)                                  // all 4 slots full
                {
                    fanTachPeriodSum = fanTachPeriodSum - fanTachPeriods[fanTachPeriodIndex];  // drop oldest period
                }
                else
                {
                    fanTachPeriodCount = fanTachPeriodCount + 1;                               // one more period in the average
                }

                fanTachPeriods[fanTachPeriodIndex] = period;                                   // save new period
                fanTachPeriodSum = fanTachPeriodSum + period;                                  // add it to the sum
                fanTachPeriodIndex = (fanTachPeriodIndex + 1) % TACH_PERIOD_SAMPLES;           // next slot, back to 0 after 3
            }
            else
            {
                fanTachPeriodCount = 0;                                                        // first edge or long gap, restart average
                fanTachPeriodSum = 0;
                fanTachPeriodIndex = 0;
            }

            fanTachLastEdge = now;                                                             // start time for next period
            fanTachHasEdge = 1;                                                                // have a starting edge
            fanTachVersion = fanTachVersion + 1;                                               // even, average ready to read
        }
    }
}
