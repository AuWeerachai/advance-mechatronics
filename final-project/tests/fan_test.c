// Fan test: steps the fan PWM through 0%, 30%, 60%, 100%, 2 seconds each.
#include "motor.h"
#include "stm32f446xx_timer_mort.h"

int main(void)
{
    const uint32_t duties[] = {0, 300, 600, 1000}; // Out of 1000.
    uint32_t i;

    initTimer2();
    initFan();

    while(1)
    {
        for(i = 0; i < 4; i++)
        {
            writeFanDuty(duties[i]);
            delayMicroseconds(2000000);
        }
    }
}
