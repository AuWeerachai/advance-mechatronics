// headers for arm control, config and motor driver
#include "motor_position.h"
#include "config_output.h"
#include "game_config.h"
#include "motor.h"
#include "stm32f446xx_interruptcontroller_mort.h"

// what the clock arm is doing right now
enum ArmMotion { ARM_STOPPED, ARM_FORWARD, ARM_REVERSING, ARM_HOMING };
// current state
static enum ArmMotion motion;
// timestamps for start, last update, last time it moved
static uint32_t startedAt, previousUpdate, lastMovement;
// encoder origin, direction sign, last pos, power sent
static int32_t origin, forwardEncoderSign, previousPosition, appliedPower;

// where the arm should be at this point, in counts
float motorTargetCounts(uint32_t elapsed, uint32_t duration, int32_t counts)
{
    // straight-line ramp over the duration
    return (float)counts * (float)elapsed / (float)duration;
}

// pd power, forward only
int32_t motorPowerMagnitude(float error, float velocity, float kp, float kd)
{
    // p on position error, d on speed
    float power = kp * error - kd * velocity;
    if(power <= 0) return 0; // Coast when the arm is ahead.
    // cap at max power
    if(power >= MOTOR_MAX_POWER) return MOTOR_MAX_POWER;
    // round down to int
    return (int32_t)power;
}

// kill the motor and go idle
void stopClockArm(void)
{
    // zero power
    writeMotorPower(0);
    // remember we sent 0
    appliedPower = 0;
    // idle
    motion = ARM_STOPPED;
}

// zero the encoder and timers for a new move
static void beginMotion(uint32_t now)
{
    // current encoder count is the new zero
    origin = readMotorEncoder();
    // no travel yet
    previousPosition = 0;
    // reset all the timestamps
    startedAt = previousUpdate = lastMovement = now;
}

// start sweeping the arm forward for the game
void startClockArm(uint32_t now)
{
    // clean stop first
    stopClockArm();
    // relearn encoder direction
    forwardEncoderSign = 0;
    // zero position and timers
    beginMotion(now);
    // go forward
    motion = ARM_FORWARD;
}

// send the arm back home
void homeClockArm(uint32_t now)
{
    // stop first
    stopClockArm();
    // start the pause timer
    startedAt = now;
    // wait, then reverse
    motion = ARM_REVERSING;
}

// run the arm controller, returns 0 on stall or limit
uint32_t updateClockArm(uint32_t now)
{
    // idle, nothing to do
    if(motion == ARM_STOPPED) return 1;
    // waiting before reversing
    if(motion == ARM_REVERSING)
    {
        // let the arm coast to a stop first
        if(now - startedAt < MOTOR_REVERSE_PAUSE_US) return 1;
        // Measure reverse travel from where the arm finishes coasting.
        beginMotion(now);
        // now drive it back
        motion = ARM_HOMING;
    }
    // time since this move started
    uint32_t elapsed = now - startedAt;
    // game time is up, done going forward
    if(motion == ARM_FORWARD && elapsed >= GAME_DURATION_US)
    {
        // stop at the end
        stopClockArm();
        // finished fine
        return 1;
    }
    // time since last update
    uint32_t interval = now - previousUpdate;
    // same tick, skip
    if(interval == 0) return 1;
    // save for next time
    previousUpdate = now;

    // -1 when homing, +1 going forward
    int32_t travelSign = motion == ARM_HOMING ? -1 : 1;
    // raw encoder travel since start
    int32_t delta = readMotorEncoder() - origin;
    // first real movement tells us which way the encoder counts
    if(forwardEncoderSign == 0 && appliedPower != 0 && delta != 0)
        forwardEncoderSign = delta > 0 ? travelSign : -travelSign;
    // travel in the move direction, positive = good
    int32_t position = delta * forwardEncoderSign * travelSign;
    // moved (or not driving), so not stalled
    if(position != previousPosition || appliedPower == 0) lastMovement = now;
    // went backwards, stalled, or homing went too far/long
    if(position < -1 || now - lastMovement >= MOTOR_STALL_TIMEOUT_US ||
       (motion == ARM_HOMING && (elapsed >= MOTOR_HOME_TRAVEL_US + MOTOR_HOME_EXTRA_US ||
                                 position >= MOTOR_TRAVEL_COUNTS + MOTOR_HOME_EXTRA_COUNTS)))
    {
        // stop the arm
        stopClockArm();
        // tell the caller it gave up
        return 0;
    }

    // arm speed in counts per second
    float velocity = (float)(position - previousPosition) * 1000000.0f / (float)interval;
    // save for next time
    previousPosition = position;
    // The reverse ramp continues slowly until PC8 trips or the search limit is reached.
    uint32_t travelTime = motion == ARM_HOMING ? MOTOR_HOME_TRAVEL_US : GAME_DURATION_US;
    // where the arm should be by now
    float target = motorTargetCounts(elapsed, travelTime, MOTOR_TRAVEL_COUNTS);
    // pd power, flipped for direction
    int32_t power = travelSign * motorPowerMagnitude(target - position, velocity,
                                                  MOTOR_POSITION_KP, MOTOR_POSITION_KD);
    // only write the motor when power changes
    if(power != appliedPower)
    {
        // send it
        writeMotorPower(power);
        // remember it
        appliedPower = power;
    }
    // still running
    return 1;
}
