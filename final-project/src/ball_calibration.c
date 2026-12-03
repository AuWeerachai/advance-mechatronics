// sensor config and calibration constants
#include "config_sensor.h"
#include "sensors.h"

// ball sensor calibration table: adc -> distance from sensor face
static const struct
{
    // raw adc reading
    int32_t adc;
    // distance from the sensor face in mm
    int32_t faceDistanceMm;
} ballCalibration[] = {
    // near to far, adc drops as the ball gets farther
    {BALL_ADC_BACK_20_CM, 200 - BALL_SENSOR_DEPTH_MM},
    {BALL_TOP_ADC, BALL_TOP_DISTANCE_MM},
    {BALL_MIDDLE_ADC, BALL_MIDDLE_DISTANCE_MM},
    {BALL_BOTTOM_ADC, BALL_BOTTOM_DISTANCE_MM},
    {BALL_ADC_BACK_70_CM, 700 - BALL_SENSOR_DEPTH_MM}
};

// turn a ball adc reading into a distance in mm
uint32_t calculateBallDistanceMm(uint32_t reading)
{
    // segment index
    unsigned int i = 0;
    // index of the last table entry
    unsigned int last = sizeof(ballCalibration) / sizeof(ballCalibration[0]) - 1;
    // interpolation scratch values
    int32_t adcSpan, distanceSpan, distance;

    // out of range, no valid reading
    if(reading < BALL_ADC_MIN || reading > BALL_ADC_MAX)
    {
        // 0 = invalid
        return 0;
    }

    // Use the two surrounding measurements. At the valid limits, extend the end segment.
    while(i + 1 < last && (int32_t)reading < ballCalibration[i + 1].adc)
    {
        // move to the next segment
        i++;
    }
    // adc and distance change across this segment
    adcSpan = ballCalibration[i].adc - ballCalibration[i + 1].adc;
    distanceSpan = ballCalibration[i + 1].faceDistanceMm - ballCalibration[i].faceDistanceMm;
    // linear interp, scaled by adcSpan to stay in ints
    distance = ballCalibration[i].faceDistanceMm * adcSpan
               + (ballCalibration[i].adc - (int32_t)reading) * distanceSpan;
    // divide back out with rounding
    return (uint32_t)((distance + adcSpan / 2) / adcSpan);
}
