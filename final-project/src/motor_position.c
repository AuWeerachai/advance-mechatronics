#include "motor_position.h"
#include "config_output.h"
#include "game_config.h"
#include "motor.h"
#include "stm32f446xx_interruptcontroller_mort.h"

enum ArmMotion { ARM_STOPPED, ARM_FORWARD, ARM_REVERSING, ARM_HOMING };
static enum ArmMotion motion;
static uint32_t startedAt, previousUpdate, lastMovement;
static int32_t origin, forwardEncoderSign, previousPosition, appliedPower;

float motorTargetCounts(uint32_t elapsed, uint32_t duration, int32_t counts)
{
    return (float)counts * (float)elapsed / (float)duration;
}

int32_t motorPowerMagnitude(float error, float velocity, float kp, float kd)
{
    float power = kp * error - kd * velocity;
    if(power <= 0) return 0; // Coast when the arm is ahead.
    if(power >= MOTOR_MAX_POWER) return MOTOR_MAX_POWER;
    return (int32_t)power;
}

void stopClockArm(void)
{
    writeMotorPower(0);
    appliedPower = 0;
    motion = ARM_STOPPED;
}

static void beginMotion(uint32_t now)
{
    origin = readMotorEncoder();
    previousPosition = 0;
    startedAt = previousUpdate = lastMovement = now;
}

void startClockArm(uint32_t now)
{
    stopClockArm();
    forwardEncoderSign = 0;
    beginMotion(now);
    motion = ARM_FORWARD;
}

void homeClockArm(uint32_t now)
{
    stopClockArm();
    startedAt = now;
    motion = ARM_REVERSING;
}

uint32_t updateClockArm(uint32_t now)
{
    if(motion == ARM_STOPPED) return 1;
    if(motion == ARM_REVERSING)
    {
        if(now - startedAt < MOTOR_REVERSE_PAUSE_US) return 1;
        // Measure reverse travel from where the arm finishes coasting.
        beginMotion(now);
        motion = ARM_HOMING;
    }
    uint32_t elapsed = now - startedAt;
    if(motion == ARM_FORWARD && elapsed >= GAME_DURATION_US)
    {
        stopClockArm();
        return 1;
    }
    uint32_t interval = now - previousUpdate;
    if(interval == 0) return 1;
    previousUpdate = now;

    int32_t travelSign = motion == ARM_HOMING ? -1 : 1;
    int32_t delta = readMotorEncoder() - origin;
    if(forwardEncoderSign == 0 && appliedPower != 0 && delta != 0)
        forwardEncoderSign = delta > 0 ? travelSign : -travelSign;
    int32_t position = delta * forwardEncoderSign * travelSign;
    if(position != previousPosition || appliedPower == 0) lastMovement = now;
    if(position < -1 || now - lastMovement >= MOTOR_STALL_TIMEOUT_US ||
       (motion == ARM_HOMING && (elapsed >= MOTOR_HOME_TRAVEL_US + MOTOR_HOME_EXTRA_US ||
                                 position >= MOTOR_TRAVEL_COUNTS + MOTOR_HOME_EXTRA_COUNTS)))
    {
        stopClockArm();
        return 0;
    }

    float velocity = (float)(position - previousPosition) * 1000000.0f / (float)interval;
    previousPosition = position;
    // The reverse ramp continues slowly until PC8 trips or the search limit is reached.
    uint32_t travelTime = motion == ARM_HOMING ? MOTOR_HOME_TRAVEL_US : GAME_DURATION_US;
    float target = motorTargetCounts(elapsed, travelTime, MOTOR_TRAVEL_COUNTS);
    int32_t power = travelSign * motorPowerMagnitude(target - position, velocity,
                                                  MOTOR_POSITION_KP, MOTOR_POSITION_KD);
    if(power != appliedPower)
    {
        writeMotorPower(power);
        appliedPower = power;
    }
    return 1;
}
