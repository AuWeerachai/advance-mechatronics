#include "stm32f446xx_adc_mort.h"
#include "stm32f446xx_rcc_mort.h"
#include "stm32f446xx_timer_mort.h"

// final project: A0/PA3 = ball, PF4 = hand, PF5 = pumping lever.
// STM32 reference manual RM0390 gives the register addresses and channel settings.

// REGISTER ADDRESS
// ADC3 offsets are in bytes from ADC3_BASE_ADDRESS.
#define ADC3_BASE_ADDRESS        ((uint32_t)0x40012200)
#define ADC_COMMON_CCR_REGISTER  ((uint32_t)0x40012304)       // common control register, shared by all three ADCs.
#define ADC3_SR_REGISTER         (ADC3_BASE_ADDRESS + 0x00)   // status register.
#define ADC3_CR1_REGISTER        (ADC3_BASE_ADDRESS + 0x04)   // control register 1.
#define ADC3_CR2_REGISTER        (ADC3_BASE_ADDRESS + 0x08)   // control register 2.
#define ADC3_SMPR1_REGISTER      (ADC3_BASE_ADDRESS + 0x0C)   // sample time register 1.
#define ADC3_SMPR2_REGISTER      (ADC3_BASE_ADDRESS + 0x10)   // sample time register 2.
#define ADC3_SQR1_REGISTER       (ADC3_BASE_ADDRESS + 0x2C)   // regular sequence register 1.
#define ADC3_SQR3_REGISTER       (ADC3_BASE_ADDRESS + 0x34)   // regular sequence register 3.

// FLAGS
// clock divider mask and setting.
#define ADC_COMMON_CCR_PRESCALER_MASK ((uint32_t)0x30000) // bits 17:16 cover the divider field.
#define ADC_COMMON_CCR_PRESCALER_DIV4 ((uint32_t)0x10000) // bits 17:16 = 0b01 divides the APB2 clock by 4.

// control flags.
#define ADC3_CR1_SCAN                ((uint32_t)0x100)      // bit 8 = 0b1 scans the channels in slot order.
#define ADC3_CR2_CONTINUOUS          ((uint32_t)0x2)        // bit 1 = 0b1 repeats the scan after the last slot.
#define ADC3_CR2_DMA                 ((uint32_t)0x100)      // bit 8 = 0b1 enables DMA requests.
#define ADC3_CR2_DMA_CONTINUE        ((uint32_t)0x200)      // bit 9 = 0b1 keeps DMA requests enabled for later scans.
#define ADC3_CR2_EOC_EACH_CONVERSION ((uint32_t)0x400)      // bit 10 = 0b1 sets EOC after each channel conversion.
#define ADC3_CR2_ENABLE              ((uint32_t)0x1)        // bit 0 = 0b1 powers up ADC3.
#define ADC3_CR2_START               ((uint32_t)0x40000000) // bit 30 = 0b1 starts the first scan.

// scan length and channel order.
#define ADC3_SQR1_THREE_READINGS     0x200000 // bits 23:20 = 0b0010 means 3 conversions (length field + 1).
#define ADC3_SQR3_SLOT1_CH3_BALL     0x0003   // bits 4:0 = 0b00011 selects channel 3, PA3, ball.
#define ADC3_SQR3_SLOT2_CH14_HAND    0x01C0   // bits 9:5 = 0b01110 selects channel 14, PF4, hand.
#define ADC3_SQR3_SLOT3_CH15_LEVER   0x3C00   // bits 14:10 = 0b01111 selects channel 15, PF5, lever.

// 480 cycles is the longest sample time. it lets the sampling capacitor settle to each input voltage.
#define ADC3_SMPR2_CH3_480_CYCLES    0x0E00  // bits 11:9 = 0b111 gives the ball input 480 ADC clock cycles.
#define ADC3_SMPR1_CH14_480_CYCLES   0x07000 // bits 14:12 = 0b111 gives the hand input 480 ADC clock cycles.
#define ADC3_SMPR1_CH15_480_CYCLES   0x38000 // bits 17:15 = 0b111 gives the lever input 480 ADC clock cycles.

// set up ADC3 to scan ball, hand and lever in order
void initADC3(void)
{
    volatile uint32_t * reg_pointer;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_ADC3, ENABLE);
    reg_pointer = (volatile uint32_t *)ADC3_CR2_REGISTER;
    *reg_pointer = 0;                                                        // stop ADC3

    reg_pointer = (volatile uint32_t *)ADC_COMMON_CCR_REGISTER;
    *reg_pointer = *reg_pointer & ~ADC_COMMON_CCR_PRESCALER_MASK;            // clear bits 17:16 to 0b00 first.
    *reg_pointer = *reg_pointer | ADC_COMMON_CCR_PRESCALER_DIV4;             // 90 MHz / 4 = 22.5 MHz ADC clock.

    reg_pointer = (volatile uint32_t *)ADC3_CR1_REGISTER;
    *reg_pointer = ADC3_CR1_SCAN;                                            // 12-bit scan, 0 to 4095 per reading

    reg_pointer = (volatile uint32_t *)ADC3_CR2_REGISTER;
    *reg_pointer = *reg_pointer | ADC3_CR2_CONTINUOUS;                       // after the last channel, start again at slot 1.
    *reg_pointer = *reg_pointer | ADC3_CR2_DMA;                              // enable DMA requests from ADC3.
    *reg_pointer = *reg_pointer | ADC3_CR2_DMA_CONTINUE;                     // keep issuing requests after DMA copies the first scan.
    *reg_pointer = *reg_pointer | ADC3_CR2_EOC_EACH_CONVERSION;              // set the end-of-conversion flag after each channel.

    reg_pointer = (volatile uint32_t *)ADC3_SQR1_REGISTER;
    *reg_pointer = ADC3_SQR1_THREE_READINGS;                                 // length field = 2 for 3 readings

    reg_pointer = (volatile uint32_t *)ADC3_SQR3_REGISTER;
    *reg_pointer = ADC3_SQR3_SLOT1_CH3_BALL;                                 // slot 1, bits 4:0 = 0b00011: channel 3, PA3, ball.
    *reg_pointer = *reg_pointer | ADC3_SQR3_SLOT2_CH14_HAND;                 // slot 2, bits 9:5 = 0b01110: channel 14, PF4, hand.
    *reg_pointer = *reg_pointer | ADC3_SQR3_SLOT3_CH15_LEVER;                // slot 3, bits 14:10 = 0b01111: channel 15, PF5, lever.

    reg_pointer = (volatile uint32_t *)ADC3_SMPR2_REGISTER;
    *reg_pointer = ADC3_SMPR2_CH3_480_CYCLES;                                // 480 sample cycles for the ball input to settle
    reg_pointer = (volatile uint32_t *)ADC3_SMPR1_REGISTER;
    *reg_pointer = ADC3_SMPR1_CH14_480_CYCLES | ADC3_SMPR1_CH15_480_CYCLES;  // channels 14 and 15: 480 sample cycles each.

    reg_pointer = (volatile uint32_t *)ADC3_SR_REGISTER;
    *reg_pointer = 0;                                                        // write 0 to clear pending ADC flags.
    reg_pointer = (volatile uint32_t *)ADC3_CR2_REGISTER;
    *reg_pointer = *reg_pointer | ADC3_CR2_ENABLE;                           // set ADON (bit 0) to power up ADC3.

    delayMicroseconds(10);                                                   // allow ADC to power up before starting conversions.
}

// start the first ADC3 scan
void startADC3(void)
{
    volatile uint32_t * reg_pointer;

    reg_pointer = (volatile uint32_t *)ADC3_CR2_REGISTER;
    *reg_pointer = *reg_pointer | ADC3_CR2_START;                           // begin the repeating three-channel scan.
}
