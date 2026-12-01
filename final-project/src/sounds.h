#ifndef SOUNDS_H
#define SOUNDS_H

#include <stdint.h>

// Game sounds on the speaker. Nothing here waits: call updateSounds() every
// main-loop pass and it changes notes when their time is up.

void startWelcomeTune(void);           // Loop the start of Fur Elise (WELCOME phase).
void startTargetBeeps(uint32_t led);   // LED 1 (top) = 3 beeps, 2 = 2 beeps, 3 (bottom) = 1 beep,
                                       // then the ball-height tone plays.
void stopSounds(void);
void updateSounds(void);

#endif
