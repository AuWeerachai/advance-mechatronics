#include "stm32f446xx_dma_controller_mort.h"
#include "stm32f446xx_adc_mort.h"
#include "stm32f446xx_rcc_mort.h"

// ADC3 scan order: ball (PA3), hand (PF4), lever (PF5)
// sensorReadings[0] = ball, [1] = hand, [2] = lever

// REGISTER ADDRESS
// byte offsets from DMA2_BASE_ADDRESS
#define DMA2_BASE_ADDRESS     ((uint32_t)0x40026400)
#define DMA2_LIFCR_REGISTER   (DMA2_BASE_ADDRESS + 0x08) // low interrupt flag clear register
#define DMA2_S0CR_REGISTER    (DMA2_BASE_ADDRESS + 0x10) // stream 0 control register
#define DMA2_S0NDTR_REGISTER  (DMA2_BASE_ADDRESS + 0x14) // stream 0 number of data items register
#define DMA2_S0PAR_REGISTER   (DMA2_BASE_ADDRESS + 0x18) // stream 0 peripheral address register
#define DMA2_S0M0AR_REGISTER  (DMA2_BASE_ADDRESS + 0x1C) // stream 0 memory 0 address register
#define DMA2_S0FCR_REGISTER   (DMA2_BASE_ADDRESS + 0x24) // stream 0 FIFO control register

// FLAGS
#define DMA2_S0CR_ENABLE             0x00000001 // bit 0 = 0b1, enable stream 0
#define DMA2_LIFCR_STREAM0_FLAGS     0x0000003D // bits 5:0, write 0b111101 to clear stream 0 transfer and error flags
#define DMA2_S0CR_CHANNEL2           0x04000000 // bits 27:25 = 0b010, channel 2 for ADC3 (RM0390 rev. 6, table 29)
#define DMA2_S0CR_MEMORY_16_BIT      0x00002000 // bits 14:13 = 0b01, 16-bit write to memory
#define DMA2_S0CR_PERIPHERAL_16_BIT  0x00000800 // bits 12:11 = 0b01, 16-bit read from ADC3
#define DMA2_S0CR_CIRCULAR           0x00000100 // bit 8 = 0b1, back to first slot after each scan
#define DMA2_S0CR_MEMORY_INCREMENT   0x00000400 // bit 10 = 0b1, next memory slot after each reading

// set up DMA2 stream 0 to copy ADC3 readings into the sensor array
void initDMA2Stream0(volatile uint16_t * destination, uint32_t numberOfValues)
{
    volatile uint32_t * reg_pointer;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA2, ENABLE);
    reg_pointer = (volatile uint32_t *)DMA2_S0CR_REGISTER;
    *reg_pointer = *reg_pointer & ~((uint32_t)DMA2_S0CR_ENABLE);   // stop stream 0 for setup
    while((*reg_pointer & DMA2_S0CR_ENABLE) != 0)                  // wait for enable bit = 0b0
    {
    }

    reg_pointer = (volatile uint32_t *)DMA2_LIFCR_REGISTER;
    *reg_pointer = DMA2_LIFCR_STREAM0_FLAGS;                       // clear flags from last transfer

    reg_pointer = (volatile uint32_t *)DMA2_S0PAR_REGISTER;
    *reg_pointer = ADC3_DR_REGISTER;                               // source = ADC3 data register address
    reg_pointer = (volatile uint32_t *)DMA2_S0M0AR_REGISTER;
    *reg_pointer = (uint32_t)destination;                          // first slot = &destination[0]
    reg_pointer = (volatile uint32_t *)DMA2_S0NDTR_REGISTER;
    *reg_pointer = numberOfValues;                                 // x readings per scan for the game

    reg_pointer = (volatile uint32_t *)DMA2_S0FCR_REGISTER;
    *reg_pointer = 0;                                              // bit 2 = 0b0, bypass FIFO
    reg_pointer = (volatile uint32_t *)DMA2_S0CR_REGISTER;
    *reg_pointer = 0;                                              // bits 7:6 = 0b00, peripheral to memory. bit 9 = 0b0, fixed ADC3 address
    *reg_pointer = *reg_pointer | DMA2_S0CR_CHANNEL2;              // channel 2 for ADC3 requests
    *reg_pointer = *reg_pointer | DMA2_S0CR_MEMORY_16_BIT;         // one uint16_t per slot
    *reg_pointer = *reg_pointer | DMA2_S0CR_PERIPHERAL_16_BIT;     // one ADC result per request
    *reg_pointer = *reg_pointer | DMA2_S0CR_CIRCULAR;              // back to destination[0] after each scan

    if(numberOfValues == 3)
    {
        *reg_pointer = *reg_pointer | DMA2_S0CR_MEMORY_INCREMENT;  // x = 3 sensors, advance 2 bytes per reading
    }

    *reg_pointer = *reg_pointer | DMA2_S0CR_ENABLE;                // ready for first ADC3 request
}
