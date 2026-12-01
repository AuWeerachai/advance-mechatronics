#ifndef SOUNDS_H
#define SOUNDS_H

#include <stdint.h>

// Game sounds on the speaker. Nothing here waits: call updateSounds() every
// main-loop pass and it changes notes when their time is up.

void startWelcomeTune(void);           // Loop the start of Fur Elise (WELCOME phase).
void startCountdownBeeps(void);        // "3, 2, 1" beeps 1 s apart, then a longer, higher "go" beep.
void startWinTune(void);               // Rising C E G C "ta-da" 3 times, then the welcome tune.
void startLoseTune(void);              // Falling high-low warble 3 times, then the welcome tune.
void startTargetBeeps(uint32_t led);   // LED 1 (top) = 3 beeps, 2 = 2 beeps, 3 (bottom) = 1 beep,
                                       // then the ball-height tone plays.
void stopSounds(void);
void updateSounds(void);

#endif
