#include "config_output.h"
#include "fan_control.h"
#include "motor.h"
#include "stm32f446xx_timer_mort.h"

static uint32_t targetRPM;
static uint32_t fanDuty;
static uint32_t previousControlTime;
static int32_t integralError;
static uint32_t previousMeasuredRPM;
static uint32_t targetChangeTime;
static uint32_t fanStarting;
static uint32_t rejectedReadings; // Tach readings rejected in a row as impossible jumps.
static const uint32_t calibrationRPM[] = FAN_CALIBRATION_RPM;
static const uint32_t calibrationDuty[] = FAN_CALIBRATION_DUTY;

static uint32_t estimateFanDuty(uint32_t rpm)
{
    uint32_t i;
    if(rpm == 0)
    {
        return 0;
    }
    if(rpm <= calibrationRPM[0])
    {
        return calibrationDuty[0];
    }
    // Interpolate between the two measured speeds surrounding the request.
    for(i = 1; i < sizeof(calibrationRPM) / sizeof(calibrationRPM[0]); i++)
    {
        if(rpm <= calibrationRPM[i])
        {
            return calibrationDuty[i - 1] + (rpm - calibrationRPM[i - 1])
                   * (calibrationDuty[i] - calibrationDuty[i - 1])
                   / (calibrationRPM[i] - calibrationRPM[i - 1]);
        }
    }
    return FAN_DUTY_SCALE;
}

void initFanControl(void)
{
    targetRPM = 0;
    fanDuty = 0;
    integralError = 0;
    previousMeasuredRPM = 0;
    fanStarting = 0;
    rejectedReadings = 0;
    previousControlTime = readTimer2();
    targetChangeTime = previousControlTime;
    writeFanDuty(0);
}

uint32_t setFanTargetRPM(uint32_t rpm)
{
    if(rpm == 0)
    {
        targetRPM = 0;
        fanDuty = 0;
        integralError = 0;
        fanStarting = 0;
        previousMeasuredRPM = 0; // Next start has no old speed to compare with.
        rejectedReadings = 0;
        writeFanDuty(0);
        return 0;
    }
    if(rpm < FAN_MIN_RUNNING_RPM)
    {
        rpm = FAN_MIN_RUNNING_RPM;
    }
    if(rpm > FAN_MAX_RPM)
    {
        rpm = FAN_MAX_RPM;
    }
    if(rpm != targetRPM)
    {
        if(targetRPM == 0)
        {
            fanStarting = 1;
            // Start immediately. While running, updateFanRPM owns the PWM.
            fanDuty = estimateFanDuty(rpm);
            writeFanDuty(fanDuty);
        }
        if((rpm > targetRPM && rpm - targetRPM >= FAN_LARGE_TARGET_CHANGE_RPM)
           || (targetRPM > rpm && targetRPM - rpm >= FAN_LARGE_TARGET_CHANGE_RPM))
        {
            targetChangeTime = readTimer2();
        }
        // Keep the current feedback correction until the next speed update.
        targetRPM = rpm;
    }
    return fanDuty;
}

uint32_t readFanTargetRPM(void)
{
    return targetRPM;
}

uint32_t readFanDuty(void)
{
    return fanDuty;
}

uint32_t updateFanRPM(uint32_t measuredRPM)
{
    uint32_t now = readTimer2();
    uint32_t elapsed = (now - previousControlTime) / 1000;
    int32_t error;
    int32_t nextIntegral;
    int32_t output;
    int32_t speedChange;
    int32_t speedRate;
    int32_t derivative;
    previousControlTime = now;

    if(targetRPM == 0)
    {
        previousMeasuredRPM = measuredRPM; // Keep tracking the fan while it coasts.
        return setFanTargetRPM(0);
    }
    if(elapsed == 0)
    {
        return fanDuty;
    }
    if(measuredRPM == 0 || measuredRPM > FAN_TACH_MAX_VALID_RPM)
    {
        // No reading yet (fan starting) or an impossible reading (tach noise):
        // keep the current PWM. Do not jump the fan or build up I on bad data.
        return fanDuty;
    }
    if(previousMeasuredRPM != 0)
    {
        // The fan cannot change speed this much between two readings; treat a big
        // jump as tach noise. If several readings in a row agree on the jump, it is
        // real (or the old value was noise), so accept it.
        uint32_t jump = measuredRPM > previousMeasuredRPM ? measuredRPM - previousMeasuredRPM
                                                          : previousMeasuredRPM - measuredRPM;
        if(jump > FAN_TACH_MAX_JUMP_RPM && rejectedReadings < FAN_TACH_MAX_REJECTED)
        {
            rejectedReadings = rejectedReadings + 1;
            return fanDuty;
        }
    }
    rejectedReadings = 0;
    if(previousMeasuredRPM == 0)
    {
        previousMeasuredRPM = measuredRPM; // First good reading: no D kick from a stale value.
        fanStarting = 1;                   // and no I until the speed settles.
    }
    // D opposes measured acceleration. A target change alone produces no D kick.
    speedChange = (int32_t)measuredRPM - (int32_t)previousMeasuredRPM;
    speedRate = speedChange * 1000 / (int32_t)elapsed;
    derivative = speedRate / FAN_KD_DIVISOR;
    previousMeasuredRPM = measuredRPM;
    if(elapsed > FAN_CONTROL_MAX_INTERVAL_MS)
    {
        elapsed = FAN_CONTROL_MAX_INTERVAL_MS;
    }
    error = (int32_t)targetRPM - (int32_t)measuredRPM;
    if(error >= -FAN_RPM_DEADBAND && error <= FAN_RPM_DEADBAND)
    {
        error = 0;
    }
    // Bound the error so spurious tach readings cannot overflow the arithmetic.
    if(error > (int32_t)FAN_MAX_RPM)
    {
        error = FAN_MAX_RPM;
    }
    if(error < -(int32_t)FAN_MAX_RPM)
    {
        error = -(int32_t)FAN_MAX_RPM;
    }
    nextIntegral = integralError;
    // The first few tach pulses can look like a steady but very low speed.
    // Wait until startup reaches 80% of the request before accumulating I.
    if(measuredRPM >= targetRPM * 8 / 10)
    {
        fanStarting = 0;
    }
    // Let the fan accelerate or coast before accumulating a steady-speed correction.
    if(fanStarting == 0 && now - targetChangeTime >= FAN_INTEGRAL_WAIT_US
       && speedRate >= -FAN_INTEGRAL_MAX_RPM_CHANGE && speedRate <= FAN_INTEGRAL_MAX_RPM_CHANGE)
    {
        nextIntegral = integralError + error * (int32_t)elapsed;
    }
    if(nextIntegral > FAN_KI_DIVISOR * (int32_t)FAN_DUTY_SCALE)
    {
        nextIntegral = FAN_KI_DIVISOR * (int32_t)FAN_DUTY_SCALE;
    }
    if(nextIntegral < -FAN_KI_DIVISOR * (int32_t)FAN_DUTY_SCALE)
    {
        nextIntegral = -FAN_KI_DIVISOR * (int32_t)FAN_DUTY_SCALE;
    }

    output = (int32_t)estimateFanDuty(targetRPM) + error / FAN_KP_DIVISOR
             + nextIntegral / FAN_KI_DIVISOR - derivative;
    // Do not accumulate more correction when PWM is already at its limit.
    if(!((output > (int32_t)FAN_DUTY_SCALE && error > 0)
         || (output < 0 && error < 0)))
    {
        integralError = nextIntegral;
    }
    if(output > (int32_t)FAN_DUTY_SCALE)
    {
        output = (int32_t)FAN_DUTY_SCALE;
    }
    if(output < 0)
    {
        output = 0;
    }
    fanDuty = (uint32_t)output;
    writeFanDuty(fanDuty);
    return fanDuty;
}

uint32_t calculateHandFanDuty(uint32_t handDistance, uint32_t minimumDuty)
{
    if(handDistance < FAN_HAND_MIN_DISTANCE_CM)
    {
        return 0;
    }
    if(handDistance >= FAN_HAND_MAX_DISTANCE_CM)
    {
        return FAN_DUTY_SCALE;
    }
    return minimumDuty + (handDistance - FAN_HAND_MIN_DISTANCE_CM) * (FAN_DUTY_SCALE - minimumDuty)
                         / (FAN_HAND_MAX_DISTANCE_CM - FAN_HAND_MIN_DISTANCE_CM);
}

uint32_t updateFanFromHand(uint32_t handDistance, uint32_t airLevel)
{
    uint32_t minimumDuty = estimateFanDuty(FAN_GAME_START_RPM);
    fanDuty = airLevel ? calculateHandFanDuty(handDistance, minimumDuty) : 0;
    writeFanDuty(fanDuty);
    return fanDuty;
}
