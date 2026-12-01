// Win tune test: plays the game's win tune once on reset, then stays silent.
// Press RESET to play it again.
#include "motor.h"
#include "sensors.h"
#include "sounds.h"
#include "speaker.h"
#include "stm32f446xx_timer_mort.h"

#define WIN_TUNE_MS 1140 // Length of the win tune notes in sounds.c (before its 1 s pause).

int main(void)
{
    uint32_t start;

    initTimer2();
    initFan();   // Fan OFF.
    initMotor(); // Motor OFF.
    initSensors();
    initSpeaker();

    startWinTune();
    start = readTimer2();
    while(readTimer2() - start < WIN_TUNE_MS * 1000)
    {
        updateSounds(); // Plays the tune notes from sounds.c.
    }
    stopSounds();       // Stop before the welcome tune would start.

    while(1)
    {
    }
}
