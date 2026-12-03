#include <stdint.h>

#ifndef SPEAKER_H
#define SPEAKER_H

void initSpeaker(void);
void playTone(uint32_t frequency);
void stopSpeaker(void);

#endif
