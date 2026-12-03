#include <stdint.h>

#ifndef STM32F446XX_ADC_MORT_H
#define STM32F446XX_ADC_MORT_H

#define ADC3_DR_REGISTER ((uint32_t)0x4001224C)

void initADC3(void);
void startADC3(void);

#endif
