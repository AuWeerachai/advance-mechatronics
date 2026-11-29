#include <assert.h>
#include <stdio.h>
#include "sensors.h"
#include "config_sensor.h"

static void settleReading(uint32_t adc, uint32_t expected)
{
    for(uint32_t i=0;i<BALL_ADC_FILTER_SAMPLES+BALL_TARGET_CONFIRM_SAMPLES;i++)
        updateBallFilter(adc);
    assert(readBallTarget()==expected);
    assert(readFilteredBallSensor()==adc);
}

int main(void)
{
    for(uint32_t adc=0;adc<4096;adc++)
    {
        uint32_t expected = 0;
        if(adc>=2500 && adc<=3200) expected = 1;
        else if(adc>=2250 && adc<=2450) expected = 2;
        else if(adc>=1700 && adc<=2100) expected = 3;
        resetBallFilter();
        for(uint32_t i=1;i<BALL_TARGET_CONFIRM_SAMPLES;i++) assert(updateBallFilter(adc)==0);
        assert(updateBallFilter(adc)==expected);
        assert(readFilteredBallSensor()==adc);
    }
    puts("PASS: constant input has no startup zero bias; all ADC acceptance boundaries are unchanged.");
    const uint32_t minimum[] = {2500,2250,1700};
    const uint32_t maximum[] = {3200,2450,2100};
    for(uint32_t i=0;i<3;i++)
    {
        resetBallFilter();
        settleReading(minimum[i],i+1);
        settleReading(minimum[i]-1,0);
        settleReading(maximum[i],i+1);
        settleReading(maximum[i]+1,0);
    }
    resetBallFilter(); settleReading(2300,2);
    assert(updateBallFilter(4095)==2 && readFilteredBallSensor()==2300);
    settleReading(2300,2);
    assert(updateBallFilter(0)==2 && readFilteredBallSensor()==2300);
    settleReading(2300,2);
    resetBallFilter();
    updateBallFilter(1000); updateBallFilter(2000); updateBallFilter(3000);
    updateBallFilter(4000); updateBallFilter(2500);
    assert(readFilteredBallSensor()==2500); // Discard 1000/4000; mean of 2000,2500,3000.
    updateBallFilter(2000);
    assert(readFilteredBallSensor()==2500); // Rolling window discarded the oldest sample.
    resetBallFilter();
    assert(readBallTarget()==0 && readFilteredBallSensor()==0);
    assert(updateBallFilter(1900)==0 && readFilteredBallSensor()==1900);
    settleReading(1900,3);
    settleReading(2200,0); settleReading(2300,2);
    settleReading(2475,0); settleReading(2800,1);
    puts("PASS: raw smoothing arithmetic, spike rejection, rolling window, reset and no-hysteresis boundaries.");
    return 0;
}
