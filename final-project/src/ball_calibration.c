#include "config_sensor.h"
#include "sensors.h"

// ball Sharp calibration, near to far (ADC drops as distance increases for ball)
static const struct
{
    int32_t adc;             // raw ball sensor reading
    int32_t faceDistanceMm;  // distance from sensor face to ball center, mm
}
ballCalibration[] =
{
    {BALL_ADC_BACK_20_CM, 200 - BALL_SENSOR_DEPTH_MM},  // ruler from sensor back, subtract sensor depth
    {BALL_TOP_ADC, BALL_TOP_DISTANCE_MM},
    {BALL_MIDDLE_ADC, BALL_MIDDLE_DISTANCE_MM},
    {BALL_BOTTOM_ADC, BALL_BOTTOM_DISTANCE_MM},
    {BALL_ADC_BACK_70_CM, 700 - BALL_SENSOR_DEPTH_MM}
};

// convert ball ADC to distance from sensor face in mm, 0 if out of range
uint32_t calculateBallDistanceMm(uint32_t reading)
{
    unsigned int i = 0;
    unsigned int last = sizeof(ballCalibration) / sizeof(ballCalibration[0]) - 1;
    int32_t adcSpan, distanceSpan, distance;

    if(reading < BALL_ADC_MIN || reading > BALL_ADC_MAX)
    {
        return 0;                                                             // invalid reading
    }

    while(i + 1 < last && (int32_t)reading < ballCalibration[i + 1].adc)      // at either limit, use the end pair
    {
        i++;                                                                  // next pair of points, toward the far end
    }

    adcSpan = ballCalibration[i].adc - ballCalibration[i + 1].adc;
    distanceSpan = ballCalibration[i + 1].faceDistanceMm - ballCalibration[i].faceDistanceMm;

    distance = ballCalibration[i].faceDistanceMm * adcSpan
               + (ballCalibration[i].adc - (int32_t)reading) * distanceSpan;  // estimate using the slope of this pair

    return (uint32_t)((distance + adcSpan / 2) / adcSpan);                    // divide back down, round to nearest mm
}
