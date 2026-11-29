#ifndef LED_H
#define LED_H

#include <stdint.h>

void initAirLEDs(void);
void writeAirLEDs(uint32_t numberOn);
void initTargetLEDs(void);
// LED1 = top, LED2 = middle, LED3 = bottom; value 1 = ON, 0 = OFF.
void writeTargetLED(uint32_t number, uint32_t value);

#endif
