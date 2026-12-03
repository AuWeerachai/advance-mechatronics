#include <stdint.h>

#ifndef LED_H
#define LED_H

void initAirLEDs(void);
void initTargetLEDs(void);

void writeAirLEDs(uint32_t numberOn);
void writeTargetLED(uint32_t number, uint32_t value);

#endif
