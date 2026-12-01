#ifndef SPEAKER_H
#define SPEAKER_H

#include <stdint.h>

// Speaker: PC6 -> PAM8302 A+ (A- to GND). Timer 3 channel 1 PWM, 50% duty.
// Volume is set with the PAM8302 board's trim pot.

void initSpeaker(void);
void playTone(uint32_t frequency); // Hz, 16 Hz or more. 0 = silent.
void stopSpeaker(void);

#endif
