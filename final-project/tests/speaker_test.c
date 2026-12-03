// Speaker test: plays a C major scale, then 1 second of silence.
#include "speaker.h"
#include "stm32f446xx_timer_mort.h"

int main(void)
{
    const uint32_t notes[] = {262, 294, 330, 349, 392, 440, 494, 523}; // Hz.
    uint32_t i;

    initTimer2();
    initSpeaker();

    while(1)
    {
        for(i = 0; i < 8; i++)
        {
            playTone(notes[i]);
            delayMicroseconds(300000);
        }
        stopSpeaker();
        delayMicroseconds(1000000);
    }
}
