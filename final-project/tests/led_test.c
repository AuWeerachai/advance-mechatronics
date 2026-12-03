// LED test: lights the air LEDs one at a time, then each target LED in turn.
#include "led.h"
#include "stm32f446xx_timer_mort.h"

int main(void)
{
    uint32_t count;
    uint32_t number;

    initTimer2();
    initAirLEDs();
    initTargetLEDs();

    while(1)
    {
        for(count = 0; count <= 10; count++)   // Air LEDs: 0 to 10 on.
        {
            writeAirLEDs(count);
            delayMicroseconds(200000);
        }
        writeAirLEDs(0);

        for(number = 1; number <= 3; number++) // Target LEDs: top, middle, bottom.
        {
            writeTargetLED(number, 1);
            delayMicroseconds(500000);
            writeTargetLED(number, 0);
        }
    }
}
