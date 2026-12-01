#include "config_sensor.h"
#include "sensors.h"

static const struct
{
    int32_t adc;
    int32_t faceDistanceMm;
} ballCalibration[] = {
    {BALL_ADC_BACK_20_CM, 200 - BALL_SENSOR_DEPTH_MM},
    {BALL_TOP_ADC, BALL_TOP_DISTANCE_MM},
    {BALL_MIDDLE_ADC, BALL_MIDDLE_DISTANCE_MM},
    {BALL_BOTTOM_ADC, BALL_BOTTOM_DISTANCE_MM},
    {BALL_ADC_BACK_70_CM, 700 - BALL_SENSOR_DEPTH_MM}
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
    distanceSpan = ballCalibration[i + 1].faceDistanceMm - ballCalibration[i].faceDistanceMm;
    distance = ballCalibration[i].faceDistanceMm * adcSpan
               + (ballCalibration[i].adc - (int32_t)reading) * distanceSpan;
    return (uint32_t)((distance + adcSpan / 2) / adcSpan);
}
