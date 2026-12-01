#include "stm32f446xx_interruptcontroller_mort.h"
#include "stm32f446xx_rcc_mort.h"
#include "stm32f446xx_timer_mort.h"

// Register addresses.
#define EXTI_IMR_REGISTER (EXTI_BASE_MORT + 0x00)
#define SYSCFG_EXTICR4_REGISTER (SYSCFG_BASE_MORT + 0x14)
#define EXTI_RTSR_REGISTER (EXTI_BASE_MORT + 0x08)
#define EXTI_FTSR_REGISTER (EXTI_BASE_MORT + 0x0C)
#define EXTI_PR_REGISTER (EXTI_BASE_MORT + 0x14)
#define NVIC_ISER1_REGISTER ((uint32_t)0xE000E104)

// Flags.
#define EXTI_IMR_LINE12_ENABLE ((uint32_t)0x1000) // Bit 12: allow EXTI12 interrupts.
#define SYSCFG_EXTICR4_LINE12_PORT_MASK ((uint32_t)0x0F) // Bits 3:0 select the port for line 12.
#define SYSCFG_EXTICR4_LINE12_PORTD ((uint32_t)0x03) // Bits 3:0 = 0011: PD12.
#define EXTI_RTSR_LINE12_ENABLE ((uint32_t)0x1000) // Bit 12: detect rising edges.
#define EXTI_FTSR_LINE12_MASK ((uint32_t)0x1000) // Bit 12: falling-edge setting.
#define EXTI_PR_LINE12_FLAG_MASK ((uint32_t)0x1000) // Bit 12: pending edge on line 12.
#define NVIC_ISER1_EXTI15_10_ENABLE ((uint32_t)0x100) // Bit 8: interrupt 40, EXTI lines 10-15.

// PD12 input level, used to confirm a tach edge is a real pulse and not a noise spike.
#define PORTD_IDR_REGISTER (GPIOD_BASE_MORT + 0x10)
#define PORTD_IDR_PIN12_MASK ((uint32_t)0x1000)
#define TACH_CONFIRM_US 3U // Real tach pulses stay HIGH for milliseconds; spikes last microseconds.

#define PORTC_MODER_REGISTER (GPIOC_BASE_MORT + 0x00)
#define PORTC_PUPDR_REGISTER (GPIOC_BASE_MORT + 0x0C)
#define PORTC_IDR_REGISTER (GPIOC_BASE_MORT + 0x10)
#define SYSCFG_EXTICR3_REGISTER (SYSCFG_BASE_MORT + 0x10)

#define PORTC_MODE_ENCODER_MASK ((uint32_t)0x00F00000)
#define PORTC_PULL_ENCODER_MASK ((uint32_t)0x00F00000)
#define PORTC_IDR_ENCODER_A_MASK ((uint32_t)0x400)
#define PORTC_IDR_ENCODER_B_MASK ((uint32_t)0x800)
#define SYSCFG_EXTICR3_ENCODER_MASK ((uint32_t)0xFF00)
#define SYSCFG_EXTICR3_ENCODER_PORTC ((uint32_t)0x2200)
#define EXTI_ENCODER_MASK ((uint32_t)0xC00)


static volatile int32_t encoderCount;
static uint32_t previousPins;

uint32_t readMotorEncoderPins(void)
{
    volatile uint32_t * reg_pointer;
    reg_pointer = (volatile uint32_t *)PORTC_IDR_REGISTER;
    return (*reg_pointer & (PORTC_IDR_ENCODER_A_MASK | PORTC_IDR_ENCODER_B_MASK)) / 0x400;
}

// Lab 5 quadrature sequence: 00, 01, 11, 10, 00 counts forward.
static void updateEncoderCount(uint32_t pins)
{
    if((previousPins == 0 && pins == 1) ||
       (previousPins == 1 && pins == 3) ||
       (previousPins == 3 && pins == 2) ||
       (previousPins == 2 && pins == 0))
    {
        encoderCount = encoderCount + 1;
    }
    else if((previousPins == 0 && pins == 2) ||
            (previousPins == 2 && pins == 3) ||
            (previousPins == 3 && pins == 1) ||
            (previousPins == 1 && pins == 0))
    {
        encoderCount = encoderCount - 1;
    }
    previousPins = pins;
}

void initMotorEncoder(void)
{
    volatile uint32_t * reg_pointer;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_SYSCFG, ENABLE);

    reg_pointer = (volatile uint32_t *)EXTI_IMR_REGISTER;
    *reg_pointer = *reg_pointer & ~EXTI_ENCODER_MASK;

    // PC10 = encoder A, PC11 = encoder B. The level shifter supplies 3.3 V signals.
    reg_pointer = (volatile uint32_t *)PORTC_MODER_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTC_MODE_ENCODER_MASK;
    reg_pointer = (volatile uint32_t *)PORTC_PUPDR_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTC_PULL_ENCODER_MASK;
    reg_pointer = (volatile uint32_t *)SYSCFG_EXTICR3_REGISTER;
    *reg_pointer = *reg_pointer & ~SYSCFG_EXTICR3_ENCODER_MASK;
    *reg_pointer = *reg_pointer | SYSCFG_EXTICR3_ENCODER_PORTC;

    // Count both edges of both encoder signals, as in Lab 5.
    reg_pointer = (volatile uint32_t *)EXTI_RTSR_REGISTER;
    *reg_pointer = *reg_pointer | EXTI_ENCODER_MASK;
    reg_pointer = (volatile uint32_t *)EXTI_FTSR_REGISTER;
    *reg_pointer = *reg_pointer | EXTI_ENCODER_MASK;
    reg_pointer = (volatile uint32_t *)EXTI_PR_REGISTER;
    *reg_pointer = EXTI_ENCODER_MASK;
    encoderCount = 0;
    previousPins = readMotorEncoderPins();
    reg_pointer = (volatile uint32_t *)EXTI_IMR_REGISTER;
    *reg_pointer = *reg_pointer | EXTI_ENCODER_MASK;
    reg_pointer = (volatile uint32_t *)NVIC_ISER1_REGISTER;
    *reg_pointer = NVIC_ISER1_EXTI15_10_ENABLE;
}

int32_t readMotorEncoder(void)
{
    return encoderCount;
}

// Only the interrupt handler changes this count after initialization.
// A 16-bit count wraps from 65535 to 0.
static volatile uint16_t fanTachPulses;
static volatile uint32_t fanTachVersion;
static volatile uint32_t fanTachLastEdge;
static volatile uint32_t fanTachPeriodSum;
static volatile uint32_t fanTachPeriodCount;
static uint32_t fanTachPeriods[4];
static uint32_t fanTachPeriodIndex;
static uint32_t fanTachHasEdge;

void initFanTachInterrupt(void)
{
    volatile uint32_t * reg_pointer;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_SYSCFG, ENABLE);

    // Disable line 12 while setting up its input and pulse count.
    reg_pointer = (volatile uint32_t *)EXTI_IMR_REGISTER;
    *reg_pointer = *reg_pointer & ~EXTI_IMR_LINE12_ENABLE;
    fanTachPulses = 0;
    fanTachVersion = 0;
    fanTachLastEdge = 0;
    fanTachPeriodSum = 0;
    fanTachPeriodCount = 0;
    fanTachPeriodIndex = 0;
    fanTachHasEdge = 0;

    // Connect Port D pin 12 to EXTI line 12.
    reg_pointer = (volatile uint32_t *)SYSCFG_EXTICR4_REGISTER;
    *reg_pointer = *reg_pointer & ~SYSCFG_EXTICR4_LINE12_PORT_MASK;
    *reg_pointer = *reg_pointer | SYSCFG_EXTICR4_LINE12_PORTD;

    // Count rising edges only: RTSR bit 12 = 1, FTSR bit 12 = 0.
    reg_pointer = (volatile uint32_t *)EXTI_RTSR_REGISTER;
    *reg_pointer = *reg_pointer | EXTI_RTSR_LINE12_ENABLE;
    reg_pointer = (volatile uint32_t *)EXTI_FTSR_REGISTER;
    *reg_pointer = *reg_pointer & ~EXTI_FTSR_LINE12_MASK;

    // Write 1 to clear an old pending flag for line 12.
    reg_pointer = (volatile uint32_t *)EXTI_PR_REGISTER;
    *reg_pointer = EXTI_PR_LINE12_FLAG_MASK;

    reg_pointer = (volatile uint32_t *)EXTI_IMR_REGISTER;
    *reg_pointer = *reg_pointer | EXTI_IMR_LINE12_ENABLE;

    // Enable the CPU interrupt shared by EXTI lines 10-15.
    // Writing 0 to the other bits leaves their enables unchanged.
    reg_pointer = (volatile uint32_t *)NVIC_ISER1_REGISTER;
    *reg_pointer = NVIC_ISER1_EXTI15_10_ENABLE;
}

uint32_t readFanTachPulses(void)
{
    return fanTachPulses;
}

uint32_t readFanTachPeriodUs(void)
{
    uint32_t version;
    uint32_t sum;
    uint32_t count;
    uint32_t lastEdge;
    // Repeat if an interrupt changes the snapshot during this read.
    do
    {
        version = fanTachVersion;
        sum = fanTachPeriodSum;
        count = fanTachPeriodCount;
        lastEdge = fanTachLastEdge;
    } while((version & 1U) != 0 || version != fanTachVersion);
    if(count == 0 || readTimer2() - lastEdge > 250000U)
    {
        return 0;
    }
    return sum / count;
}

// This name must match the interrupt vector in the supplied startup file.
void EXTI15_10_IRQHandler(void)
{
    uint32_t pending;
    uint32_t enabled;
    volatile uint32_t * reg_pointer;

    reg_pointer = (volatile uint32_t *)EXTI_PR_REGISTER;
    pending = *reg_pointer;
    reg_pointer = (volatile uint32_t *)EXTI_IMR_REGISTER;
    enabled = *reg_pointer;

    uint32_t encoderFlags = pending & enabled & EXTI_ENCODER_MASK;
    if(encoderFlags != 0)
    {
        reg_pointer = (volatile uint32_t *)EXTI_PR_REGISTER;
        *reg_pointer = encoderFlags;
        updateEncoderCount(readMotorEncoderPins());
    }
    if((pending & enabled & EXTI_PR_LINE12_FLAG_MASK) != 0)
    {
        // Clear this flag before counting, so another edge can be recorded.
        reg_pointer = (volatile uint32_t *)EXTI_PR_REGISTER;
        *reg_pointer = EXTI_PR_LINE12_FLAG_MASK;

        // Wait a few microseconds, then check the pin is still HIGH.
        // A noise spike is already gone by then, so it is not counted.
        uint32_t edgeTime = readTimer2();
        while(readTimer2() - edgeTime < TACH_CONFIRM_US)
        {
        }
        reg_pointer = (volatile uint32_t *)PORTD_IDR_REGISTER;
        if((*reg_pointer & PORTD_IDR_PIN12_MASK) == 0)
        {
            return; // Spike, not a pulse.
        }

        fanTachPulses = (uint16_t)(fanTachPulses + 1);
        {
            uint32_t now = readTimer2();
            uint32_t period = now - fanTachLastEdge;
            // Ignore edges too close together for this fan. Keep the previous
            // valid edge so one short glitch cannot create a false high speed.
            // 4000 us = 7500 RPM at 2 pulses/rev; the fan tops out near 6400 RPM (4.7 ms).
            if(fanTachHasEdge == 0 || period >= 4000U)
            {
                fanTachVersion = fanTachVersion + 1;
                if(fanTachHasEdge != 0 && period <= 250000U)
                {
                    if(fanTachPeriodCount == 4)
                    {
                        fanTachPeriodSum = fanTachPeriodSum - fanTachPeriods[fanTachPeriodIndex];
                    }
                    else
                    {
                        fanTachPeriodCount = fanTachPeriodCount + 1;
                    }
                    fanTachPeriods[fanTachPeriodIndex] = period;
                    fanTachPeriodSum = fanTachPeriodSum + period;
                    fanTachPeriodIndex = (fanTachPeriodIndex + 1) % 4;
                }
                else
                {
                    fanTachPeriodCount = 0;
                    fanTachPeriodSum = 0;
                    fanTachPeriodIndex = 0;
                }
                fanTachLastEdge = now;
                fanTachHasEdge = 1;
                fanTachVersion = fanTachVersion + 1;
            }
        }
    }
}
