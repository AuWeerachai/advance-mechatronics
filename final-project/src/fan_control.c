#include "config_output.h"
#include "fan_control.h"
#include "motor.h"
#include "stm32f446xx_timer_mort.h"

static uint32_t targetRPM;            // requested fan speed, RPM
static uint32_t fanDuty;              // applied PWM duty, 0 to 1000
static uint32_t previousControlTime;  // last control update, Timer 2 time in us
static int32_t integralError;         // accumulated RPM error x ms
static uint32_t previousMeasuredRPM;  // last accepted tach speed, RPM
static uint32_t targetChangeTime;     // time of last large target change, us
static uint32_t fanStarting;          // 1 while the fan spins up, pause integral updates
static uint32_t rejectedReadings;     // large tach jumps skipped in a row

// measured fan speeds and matching PWM duties
static const uint32_t calibrationRPM[] = FAN_CALIBRATION_RPM;
static const uint32_t calibrationDuty[] = FAN_CALIBRATION_DUTY;

// reset fan speed control and start with PWM off
void initFanControl(void)
{
    targetRPM = 0;
    fanDuty = 0;
    integralError = 0;
    previousMeasuredRPM = 0;
    fanStarting = 0;
    rejectedReadings = 0;

    previousControlTime = readTimer2();  // Timer 2 time in us
    targetChangeTime = previousControlTime;
    writeFanDuty(0);                     // start with fan off
}

// estimate PWM duty from the measured fan RPM curve
static uint32_t estimateFanDuty(uint32_t rpm)
{
    uint32_t i;

    if(rpm == 0)                                                   // # IF the requested RPM is zero
    {
        return 0;                                                  // fan off
    }

    if(rpm <= calibrationRPM[0])                                   // # IF the requested RPM is at or below the first measured RPM
    {
        return calibrationDuty[0];                                 // lowest measured duty
    }

    for(i = 1; i < sizeof(calibrationRPM) / sizeof(calibrationRPM[0]); i++)
    {
        if(rpm <= calibrationRPM[i])                               // # IF this pair of table entries covers the requested RPM
        {
            return calibrationDuty[i - 1] + (rpm - calibrationRPM[i - 1])
                   * (calibrationDuty[i] - calibrationDuty[i - 1])
                   / (calibrationRPM[i] - calibrationRPM[i - 1]);  // interpolate duty between these two speeds
        }
    }

    return FAN_DUTY_SCALE;                                         // above the measured range, full duty
}


// set the fan speed in RPM and return the current PWM duty
uint32_t setFanTargetRPM(uint32_t rpm)
{
    if(rpm == 0)                                                                // # IF the game sets fan speed to zero, turn off PWM
    {
        targetRPM = 0;
        fanDuty = 0;
        integralError = 0;
        fanStarting = 0;
        previousMeasuredRPM = 0;                                                // clear old tach speed for the next start
        rejectedReadings = 0;
        writeFanDuty(0);
        return 0;                                                               // fan off
    }

    if(rpm < FAN_MIN_RUNNING_RPM)                                               // # IF the requested RPM is below the minimum running speed
    {
        rpm = FAN_MIN_RUNNING_RPM;                                              // lowest running speed
    }

    if(rpm > FAN_MAX_RPM)                                                       // # IF the requested RPM exceeds the fan speed limit
    {
        rpm = FAN_MAX_RPM;                                                      // highest allowed speed
    }

    if(rpm != targetRPM)                                                        // # IF the target RPM changed
    {
        if(targetRPM == 0)                                                      // # IF the fan is starting from an off command
        {
            fanStarting = 1;                                                    // let the fan spin up before adding up speed error
            fanDuty = estimateFanDuty(rpm);                                     // starting PWM from the measured fan curve
            writeFanDuty(fanDuty);                                              // apply now, before the next tach reading
        }

        if((rpm > targetRPM && rpm - targetRPM >= FAN_LARGE_TARGET_CHANGE_RPM)  // # IF the target changed by a large amount in either direction
           || (targetRPM > rpm && targetRPM - rpm >= FAN_LARGE_TARGET_CHANGE_RPM))
        {
            targetChangeTime = readTimer2();                                    // give the fan time to respond before adding up error again
        }
        targetRPM = rpm;                                                        // feedback uses this target on the next tach update
    }

    return fanDuty;
}

// read the requested fan RPM
uint32_t readFanTargetRPM(void)
{
    return targetRPM;
}

// read the applied fan duty, 0 to 1000
uint32_t readFanDuty(void)
{
    return fanDuty;
}

// use the tachometer reading to adjust PWM toward the target RPM
uint32_t updateFanRPM(uint32_t measuredRPM)
{
    uint32_t now = readTimer2();                                                      // Timer 2 time in us
    uint32_t elapsed = (now - previousControlTime) / 1000;                            // time between updates in ms
    int32_t error;
    int32_t nextIntegral;
    int32_t output;
    int32_t speedChange;
    int32_t speedRate;
    int32_t derivative;
    previousControlTime = now;

    if(targetRPM == 0)                                                                // # IF the game has set the fan speed to zero
    {
        previousMeasuredRPM = measuredRPM;                                            // copy the tach reading here, the next call resets it to zero
        return setFanTargetRPM(0);                                                    // turn off PWM, reset fan control and return zero duty
    }

    if(elapsed == 0)                                                                  // # IF less than 1 ms passed since the last update
    {
        return fanDuty;                                                               // keep the current PWM until a full millisecond has passed
    }

    if(measuredRPM == 0 || measuredRPM > FAN_TACH_MAX_VALID_RPM)                      // # IF the tach reading is zero or too high
    {
        return fanDuty;                                                               // keep the current PWM until a usable reading arrives
    }

    if(previousMeasuredRPM != 0)                                                      // # IF there is a previous speed to compare against
    {
        uint32_t jump = measuredRPM > previousMeasuredRPM ? measuredRPM - previousMeasuredRPM
                                                          : previousMeasuredRPM - measuredRPM;

        if(jump > FAN_TACH_MAX_JUMP_RPM && rejectedReadings < FAN_TACH_MAX_REJECTED)  // # IF RPM jumped and fewer than 3 readings have been skipped in a row
        {
            rejectedReadings = rejectedReadings + 1;                                  // count this skip so a real speed change gets through
            return fanDuty;
        }
    }

    rejectedReadings = 0;                                                             // accepted this reading, start the skip count over

    if(previousMeasuredRPM == 0)                                                      // # IF this is the first accepted tach reading
    {
        previousMeasuredRPM = measuredRPM;                                            // use this speed as the baseline so the first speed change is zero
        fanStarting = 1;
    }

    speedChange = (int32_t)measuredRPM - (int32_t)previousMeasuredRPM;
    speedRate = speedChange * 1000 / (int32_t)elapsed;                                // measured speed change in RPM/s
    derivative = speedRate / FAN_KD_DIVISOR;                                          // rising RPM reduces PWM, falling RPM increases it
    previousMeasuredRPM = measuredRPM;

    if(elapsed > FAN_CONTROL_MAX_INTERVAL_MS)                                         // # IF there was a long gap between readings
    {
        elapsed = FAN_CONTROL_MAX_INTERVAL_MS;                                        // count at most 1 second of error for this update
    }

    error = (int32_t)targetRPM - (int32_t)measuredRPM;                                // positive means too slow, negative means too fast

    if(error >= -FAN_RPM_DEADBAND && error <= FAN_RPM_DEADBAND)                       // # IF the measured speed is within 30 RPM of target
    {
        error = 0;                                                                    // skip the proportional correction and add no new integral error
    }

    if(error > (int32_t)FAN_MAX_RPM)                                                  // # IF the positive RPM error exceeds the limit
    {
        error = FAN_MAX_RPM;
    }

    if(error < -(int32_t)FAN_MAX_RPM)                                                 // # IF the negative RPM error exceeds the limit
    {
        error = -(int32_t)FAN_MAX_RPM;
    }

    nextIntegral = integralError;                                                     // start with the error saved from the last update

    if(measuredRPM >= targetRPM * 8 / 10)                                             // # IF the fan reached 80% of target speed
    {
        fanStarting = 0;                                                              // end startup so the integral term can update once speed settles
    }

    if(fanStarting == 0 && now - targetChangeTime >= FAN_INTEGRAL_WAIT_US             // # IF startup is over, the wait has passed and RPM is changing slowly
       && speedRate >= -FAN_INTEGRAL_MAX_RPM_CHANGE && speedRate <= FAN_INTEGRAL_MAX_RPM_CHANGE)
    {
        nextIntegral = integralError + error * (int32_t)elapsed;                      // add speed error over time to correct a persistent speed mismatch
    }

    if(nextIntegral > FAN_KI_DIVISOR * (int32_t)FAN_DUTY_SCALE)                       // # IF the saved-up error would add more than full PWM
    {
        nextIntegral = FAN_KI_DIVISOR * (int32_t)FAN_DUTY_SCALE;                      // cap the integral contribution at +1000 duty units (full PWM)
    }

    if(nextIntegral < -FAN_KI_DIVISOR * (int32_t)FAN_DUTY_SCALE)                      // # IF the saved-up error would subtract more than full PWM
    {
        nextIntegral = -FAN_KI_DIVISOR * (int32_t)FAN_DUTY_SCALE;                     // cap the integral contribution at -1000 duty units
    }

    output = (int32_t)estimateFanDuty(targetRPM) + error / FAN_KP_DIVISOR
             + nextIntegral / FAN_KI_DIVISOR - derivative;                            // start with PWM from the table, then correct for speed error and speed change

    if(!((output > (int32_t)FAN_DUTY_SCALE && error > 0)                              // # IF the error would not push PWM further above 100% or below 0%
         || (output < 0 && error < 0)))
    {
        integralError = nextIntegral;                                                 // save this error total for the next update
    }

    if(output > (int32_t)FAN_DUTY_SCALE)                                              // # IF requested duty is above 100%
    {
        output = (int32_t)FAN_DUTY_SCALE;
    }

    if(output < 0)                                                                    // # IF requested duty is below 0%
    {
        output = 0;
    }

    fanDuty = (uint32_t)output;
    writeFanDuty(fanDuty);                                                            // send the final duty to the fan
    return fanDuty;
}

// map hand distance in cm to PWM duty
uint32_t calculateHandFanDuty(uint32_t handDistance, uint32_t minimumDuty)
{
    if(handDistance < FAN_HAND_MIN_DISTANCE_CM)                                    // # IF the hand is too close to run the fan
    {
        return 0;                                                                  // below hand range, fan off
    }

    if(handDistance >= FAN_HAND_MAX_DISTANCE_CM)                                   // # IF the hand is far enough for full duty
    {
        return FAN_DUTY_SCALE;                                                     // upper end of hand range, full duty
    }

    return minimumDuty + (handDistance - FAN_HAND_MIN_DISTANCE_CM) * (FAN_DUTY_SCALE - minimumDuty)
                         / (FAN_HAND_MAX_DISTANCE_CM - FAN_HAND_MIN_DISTANCE_CM);  // scale between minimum and full duty
}

// apply hand-controlled fan duty while air remains
uint32_t updateFanFromHand(uint32_t handDistance, uint32_t airLevel)
{
    uint32_t minimumDuty = estimateFanDuty(FAN_GAME_START_RPM);                // duty for the game starting RPM
    fanDuty = airLevel ? calculateHandFanDuty(handDistance, minimumDuty) : 0;  // empty tank, duty = 0
    writeFanDuty(fanDuty);
    return fanDuty;
}
