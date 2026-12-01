#include "config_sensor.h"
#include "sensors.h"

static const struct
{
    int32_t adc;
    int32_t backDistanceMm;
} ballCalibration[] = {
    {BALL_ADC_BACK_20_CM, 200},
    {BALL_ADC_BACK_30_CM, 300},
    {BALL_ADC_BACK_40_CM, 400},
    {BALL_ADC_BACK_50_CM, 500},
    {BALL_ADC_BACK_60_CM, 600},
    {BALL_ADC_BACK_70_CM, 700}
};

uint32_t calculateBallDistanceMm(uint32_t reading)
{
    unsigned int i = 0;
    unsigned int last = sizeof(ballCalibration) / sizeof(ballCalibration[0]) - 1;
    int32_t adcSpan, distanceSpan, distance;

    if(reading < BALL_ADC_MIN || reading > BALL_ADC_MAX)
    {
        return 0;
    }

    // Use the two surrounding measurements. At the valid limits, extend the end segment.
    while(i + 1 < last && (int32_t)reading < ballCalibration[i + 1].adc)
    {
        i++;
    }
    adcSpan = ballCalibration[i].adc - ballCalibration[i + 1].adc;
    distanceSpan = ballCalibration[i + 1].backDistanceMm - ballCalibration[i].backDistanceMm;
    distance = ballCalibration[i].backDistanceMm * adcSpan
               + (ballCalibration[i].adc - (int32_t)reading) * distanceSpan;
    return (uint32_t)((distance + adcSpan / 2) / adcSpan - BALL_SENSOR_DEPTH_MM);
}
