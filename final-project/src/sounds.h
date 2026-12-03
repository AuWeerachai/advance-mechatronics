#include <stdint.h>

#ifndef SOUNDS_H
#define SOUNDS_H

void updateSounds(void);
void stopSounds(void);

void startWelcomeTune(void);
void startCountdownBeeps(void);

void startTargetBeeps(uint32_t led);

void startWinTune(void);
void startLoseTune(void);

#endif
