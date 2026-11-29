// Host-only: feed recorded timestamp,ADC pairs through the actual firmware filter.
#include <stdio.h>
#include "sensors.h"

int main(void)
{
    unsigned int stamp;
    unsigned int raw;
    resetBallFilter();
    puts("time_us,adc,filtered_adc,target");
    while(scanf("%u,%u", &stamp, &raw) == 2)
    {
        unsigned int target = updateBallFilter(raw);
        printf("%u,%u,%u,%u\n", stamp, raw, readFilteredBallSensor(), target);
    }
    return 0;
}
