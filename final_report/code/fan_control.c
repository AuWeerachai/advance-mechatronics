// configs, fan api, pwm writer and timer
#include "config_output.h"
#include "fan_control.h"
#include "motor.h"
#include "stm32f446xx_timer_mort.h"

// rpm we're aiming for
static uint32_t targetRPM;
// current pwm duty
static uint32_t fanDuty;
// last time the pid ran
static uint32_t previousControlTime;
// accumulated I term
static int32_t integralError;
// last accepted tach rpm
static uint32_t previousMeasuredRPM;
// when the target last jumped a lot
static uint32_t targetChangeTime;
// 1 while spinning up, holds off I
static uint32_t fanStarting;
static uint32_t rejectedReadings; // Tach readings rejected in a row as impossible jumps.
// measured rpm vs duty lookup table
static const uint32_t calibrationRPM[] = FAN_CALIBRATION_RPM;
static const uint32_t calibrationDuty[] = FAN_CALIBRATION_DUTY;

// feedforward: guess duty for an rpm from the table
static uint32_t estimateFanDuty(uint32_t rpm)
{
    // loop counter
    uint32_t i;
    // 0 rpm means off
    if(rpm == 0)
    {
        // fan off
        return 0;
    }
    // below the table, use the lowest duty
    if(rpm <= calibrationRPM[0])
    {
        // smallest calibrated duty
        return calibrationDuty[0];
    }
    // Interpolate between the two measured speeds surrounding the request.
    for(i = 1; i < sizeof(calibrationRPM) / sizeof(calibrationRPM[0]); i++)
    {
        // found the upper point
        if(rpm <= calibrationRPM[i])
        {
            // linear interp between the two points
            return calibrationDuty[i - 1] + (rpm - calibrationRPM[i - 1])
                   * (calibrationDuty[i] - calibrationDuty[i - 1])
                   / (calibrationRPM[i] - calibrationRPM[i - 1]);
        }
    }
    // above the table, full duty
    return FAN_DUTY_SCALE;
}

// reset the controller and turn the fan off
void initFanControl(void)
{
    // clear all controller state
    targetRPM = 0;
    fanDuty = 0;
    integralError = 0;
    previousMeasuredRPM = 0;
    fanStarting = 0;
    rejectedReadings = 0;
    // start the timing clock
    previousControlTime = readTimer2();
    // treat now as the last target change
    targetChangeTime = previousControlTime;
    // fan off
    writeFanDuty(0);
}

// set a new rpm target, returns the duty
uint32_t setFanTargetRPM(uint32_t rpm)
{
    // 0 means stop the fan
    if(rpm == 0)
    {
        // wipe everything and kill the pwm
        targetRPM = 0;
        fanDuty = 0;
        integralError = 0;
        fanStarting = 0;
        previousMeasuredRPM = 0; // Next start has no old speed to compare with.
        // clear the noise counter
        rejectedReadings = 0;
        // fan off
        writeFanDuty(0);
        // duty is 0
        return 0;
    }
    // too slow to run, bump to min
    if(rpm < FAN_MIN_RUNNING_RPM)
    {
        // clamp up
        rpm = FAN_MIN_RUNNING_RPM;
    }
    // too fast, cap it
    if(rpm > FAN_MAX_RPM)
    {
        // clamp down
        rpm = FAN_MAX_RPM;
    }
    // only act on an actual change
    if(rpm != targetRPM)
    {
        // fan was off, so this is a fresh start
        if(targetRPM == 0)
        {
            // mark startup so I waits
            fanStarting = 1;
            // Start immediately. While running, updateFanRPM owns the PWM.
            fanDuty = estimateFanDuty(rpm);
            // push the starting duty now
            writeFanDuty(fanDuty);
        }
        // big target change either way
        if((rpm > targetRPM && rpm - targetRPM >= FAN_LARGE_TARGET_CHANGE_RPM)
           || (targetRPM > rpm && targetRPM - rpm >= FAN_LARGE_TARGET_CHANGE_RPM))
        {
            // note when it happened so I waits
            targetChangeTime = readTimer2();
        }
        // Keep the current feedback correction until the next speed update.
        targetRPM = rpm;
    }
    // current duty
    return fanDuty;
}

// getter for target rpm
uint32_t readFanTargetRPM(void)
{
    // current target
    return targetRPM;
}

// getter for current duty
uint32_t readFanDuty(void)
{
    // current duty
    return fanDuty;
}

// pid step, run on each new tach reading
uint32_t updateFanRPM(uint32_t measuredRPM)
{
    // time now in us
    uint32_t now = readTimer2();
    // ms since last update
    uint32_t elapsed = (now - previousControlTime) / 1000;
    // pid scratch vars
    int32_t error;
    int32_t nextIntegral;
    int32_t output;
    int32_t speedChange;
    int32_t speedRate;
    int32_t derivative;
    // remember for next time
    previousControlTime = now;

    // no target, keep fan off
    if(targetRPM == 0)
    {
        previousMeasuredRPM = measuredRPM; // Keep tracking the fan while it coasts.
        // make sure it's off
        return setFanTargetRPM(0);
    }
    // no time passed, nothing to do
    if(elapsed == 0)
    {
        // keep the same duty
        return fanDuty;
    }
    // zero or crazy-high reading
    if(measuredRPM == 0 || measuredRPM > FAN_TACH_MAX_VALID_RPM)
    {
        // No reading yet (fan starting) or an impossible reading (tach noise):
        // keep the current PWM. Do not jump the fan or build up I on bad data.
        return fanDuty;
    }
    // have an old reading to compare against
    if(previousMeasuredRPM != 0)
    {
        // The fan cannot change speed this much between two readings; treat a big
        // jump as tach noise. If several readings in a row agree on the jump, it is
        // real (or the old value was noise), so accept it.
        uint32_t jump = measuredRPM > previousMeasuredRPM ? measuredRPM - previousMeasuredRPM
                                                          : previousMeasuredRPM - measuredRPM;
        // too big a jump, ignore a few in a row
        if(jump > FAN_TACH_MAX_JUMP_RPM && rejectedReadings < FAN_TACH_MAX_REJECTED)
        {
            // count the rejected reading
            rejectedReadings = rejectedReadings + 1;
            // keep the current duty
            return fanDuty;
        }
    }
    // reading accepted, reset noise counter
    rejectedReadings = 0;
    // first good reading since start
    if(previousMeasuredRPM == 0)
    {
        previousMeasuredRPM = measuredRPM; // First good reading: no D kick from a stale value.
        fanStarting = 1;                   // and no I until the speed settles.
    }
    // D opposes measured acceleration. A target change alone produces no D kick.
    speedChange = (int32_t)measuredRPM - (int32_t)previousMeasuredRPM;
    // rpm per second
    speedRate = speedChange * 1000 / (int32_t)elapsed;
    // scale down to get the D term
    derivative = speedRate / FAN_KD_DIVISOR;
    // save for next time
    previousMeasuredRPM = measuredRPM;
    // cap dt so a long gap doesn't blow up I
    if(elapsed > FAN_CONTROL_MAX_INTERVAL_MS)
    {
        // clamp it
        elapsed = FAN_CONTROL_MAX_INTERVAL_MS;
    }
    // positive means fan is too slow
    error = (int32_t)targetRPM - (int32_t)measuredRPM;
    // small errors count as zero
    if(error >= -FAN_RPM_DEADBAND && error <= FAN_RPM_DEADBAND)
    {
        // inside deadband
        error = 0;
    }
    // Bound the error so spurious tach readings cannot overflow the arithmetic.
    if(error > (int32_t)FAN_MAX_RPM)
    {
        // clamp high
        error = FAN_MAX_RPM;
    }
    // too negative
    if(error < -(int32_t)FAN_MAX_RPM)
    {
        // clamp low
        error = -(int32_t)FAN_MAX_RPM;
    }
    // start from the current I
    nextIntegral = integralError;
    // The first few tach pulses can look like a steady but very low speed.
    // Wait until startup reaches 80% of the request before accumulating I.
    if(measuredRPM >= targetRPM * 8 / 10)
    {
        // close enough, startup done
        fanStarting = 0;
    }
    // Let the fan accelerate or coast before accumulating a steady-speed correction.
    if(fanStarting == 0 && now - targetChangeTime >= FAN_INTEGRAL_WAIT_US
       && speedRate >= -FAN_INTEGRAL_MAX_RPM_CHANGE && speedRate <= FAN_INTEGRAL_MAX_RPM_CHANGE)
    {
        // accumulate error over time
        nextIntegral = integralError + error * (int32_t)elapsed;
    }
    // cap I so it can't wind up past full duty
    if(nextIntegral > FAN_KI_DIVISOR * (int32_t)FAN_DUTY_SCALE)
    {
        // clamp high
        nextIntegral = FAN_KI_DIVISOR * (int32_t)FAN_DUTY_SCALE;
    }
    // same cap on the negative side
    if(nextIntegral < -FAN_KI_DIVISOR * (int32_t)FAN_DUTY_SCALE)
    {
        // clamp low
        nextIntegral = -FAN_KI_DIVISOR * (int32_t)FAN_DUTY_SCALE;
    }

    // feedforward plus P, I and D
    output = (int32_t)estimateFanDuty(targetRPM) + error / FAN_KP_DIVISOR
             + nextIntegral / FAN_KI_DIVISOR - derivative;
    // Do not accumulate more correction when PWM is already at its limit.
    if(!((output > (int32_t)FAN_DUTY_SCALE && error > 0)
         || (output < 0 && error < 0)))
    {
        // ok to keep the new I
        integralError = nextIntegral;
    }
    // cap at full duty
    if(output > (int32_t)FAN_DUTY_SCALE)
    {
        // clamp
        output = (int32_t)FAN_DUTY_SCALE;
    }
    // no negative duty
    if(output < 0)
    {
        // clamp
        output = 0;
    }
    // save the final duty
    fanDuty = (uint32_t)output;
    // push it to the fan
    writeFanDuty(fanDuty);
    // return what we wrote
    return fanDuty;
}

// map hand distance to a duty, closer means slower
uint32_t calculateHandFanDuty(uint32_t handDistance, uint32_t minimumDuty)
{
    // hand too close, fan off
    if(handDistance < FAN_HAND_MIN_DISTANCE_CM)
    {
        // off
        return 0;
    }
    // hand far away, full blast
    if(handDistance >= FAN_HAND_MAX_DISTANCE_CM)
    {
        // max duty
        return FAN_DUTY_SCALE;
    }
    // linear from min duty to full over the hand range
    return minimumDuty + (handDistance - FAN_HAND_MIN_DISTANCE_CM) * (FAN_DUTY_SCALE - minimumDuty)
                         / (FAN_HAND_MAX_DISTANCE_CM - FAN_HAND_MIN_DISTANCE_CM);
}

// direct hand control, only if the player has air
uint32_t updateFanFromHand(uint32_t handDistance, uint32_t airLevel)
{
    // duty that hits the game start rpm
    uint32_t minimumDuty = estimateFanDuty(FAN_GAME_START_RPM);
    // no air, no fan
    fanDuty = airLevel ? calculateHandFanDuty(handDistance, minimumDuty) : 0;
    // push it
    writeFanDuty(fanDuty);
    // return the duty
    return fanDuty;
}
