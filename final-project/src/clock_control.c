#include "clock_control.h"
#include "config_output.h"
#include "game_config.h"
#include "motor.h"
#include "stm32f446xx_interruptcontroller_mort.h"

enum ArmMotion { ARM_STOPPED, ARM_FORWARD, ARM_REVERSING, ARM_HOMING };
static enum ArmMotion motion;                                               // current arm motion
static uint32_t startedAt, previousUpdate, lastMovement;                    // move start, last control update and stall timer, in us
static int32_t origin, forwardEncoderSign, previousPosition, appliedPower;  // encoder zero, forward count sign, last travel count and signed PWM

static void beginMotion(uint32_t now);

// start the forward clock sweep for a new game
void startClockArm(uint32_t now)
{
    stopClockArm();          // remove power from the previous move
    forwardEncoderSign = 0;  // learn the encoder sign on the first powered movement
    beginMotion(now);        // save the forward starting position and time
    motion = ARM_FORWARD;    // drive toward END on the next update
}

// pause the motor before driving the arm back to START
void homeClockArm(uint32_t now)
{
    stopClockArm();          // remove motor power before reversing
    startedAt = now;         // start the reverse pause timer
    motion = ARM_REVERSING;  // wait for the pause before applying reverse PWM
}

// update motor power from the encoder, return 0 on a motion fault
uint32_t updateClockArm(uint32_t now)
{
    if(motion == ARM_STOPPED) return 1;                                                        // # IF idle, return 1 (no fault)

    if(motion == ARM_REVERSING)                                                                // # IF waiting to reverse
    {
        if(now - startedAt < MOTOR_REVERSE_PAUSE_US) return 1;                                 // # IF the pause is incomplete, leave PWM off

        beginMotion(now);                                                                      // measure return travel from where the arm finished coasting
        motion = ARM_HOMING;                                                                   // drive toward START
    }

    uint32_t elapsed = now - startedAt;                                                        // us since this move began

    if(motion == ARM_FORWARD && elapsed >= GAME_DURATION_US)                                   // # IF the forward sweep time has elapsed
    {
        stopClockArm();                                                                        // turn off motor drive
        return 1;                                                                              // report normal completion
    }

    uint32_t interval = now - previousUpdate;                                                  // us since the last control update

    if(interval == 0) return 1;                                                                // # IF no time elapsed, skip the speed calculation
    previousUpdate = now;

    int32_t travelSign = motion == ARM_HOMING ? -1 : 1;                                        // forward = +1, homing = -1
    int32_t delta = readMotorEncoder() - origin;                                               // encoder counts since this move began

    if(forwardEncoderSign == 0 && appliedPower != 0 && delta != 0)                             // # IF the first powered movement changed the encoder count
        forwardEncoderSign = delta > 0 ? travelSign : -travelSign;                             // save which encoder sign means forward

    int32_t position = delta * forwardEncoderSign * travelSign;                                // positive counts mean travel in the commanded direction

    if(position != previousPosition || appliedPower == 0) lastMovement = now;                  // # IF position changed or PWM is off, restart the stall timer

    if(position < -1 || now - lastMovement >= MOTOR_STALL_TIMEOUT_US ||                        // # IF travel is backward by 2+ counts, the motor stalls, or homing exceeds a limit
       (motion == ARM_HOMING && (elapsed >= MOTOR_HOME_TRAVEL_US + MOTOR_HOME_EXTRA_US ||      // homing time limit
                                 position >= MOTOR_TRAVEL_COUNTS + MOTOR_HOME_EXTRA_COUNTS)))  // homing travel limit
    {
        stopClockArm();                                                                        // cut motor power
        return 0;                                                                              // report a motion fault to the game
    }

    float velocity = (float)(position - previousPosition) * 1000000.0f / (float)interval;      // measured speed in counts per second
    previousPosition = position;                                                               // save position for the next speed calculation

    uint32_t travelTime = motion == ARM_HOMING ? MOTOR_HOME_TRAVEL_US : GAME_DURATION_US;      // use the homing time or the full game time for one sweep
    float target = motorTargetCounts(elapsed, travelTime, MOTOR_TRAVEL_COUNTS);                // target position at this time, in counts
    int32_t power = travelSign * motorPowerMagnitude(target - position, velocity,              // use position error and speed to set PWM and direction
                                                  MOTOR_POSITION_KP, MOTOR_POSITION_KD);

    if(power != appliedPower)                                                                  // # IF the new command differs from the applied PWM
    {
        writeMotorPower(power);                                                                // apply signed PWM to the motor
        appliedPower = power;                                                                  // remember the command sent
    }

    return 1;                                                                                  // update complete, no fault
}

// turn off motor PWM and stop tracking this move
void stopClockArm(void)
{
    writeMotorPower(0);    // disable motor drive
    appliedPower = 0;
    motion = ARM_STOPPED;  // skip position updates until the next move
}

// save the starting encoder count and time for this move
static void beginMotion(uint32_t now)
{
    origin = readMotorEncoder();                      // measure travel from this encoder reading
    previousPosition = 0;                             // start at zero relative counts
    startedAt = previousUpdate = lastMovement = now;  // start the sweep, speed and stall timers together
}

// calculate the target encoder count from elapsed time
float motorTargetCounts(uint32_t elapsed, uint32_t duration, int32_t counts)
{
    return (float)counts * (float)elapsed / (float)duration;  // half the travel time gives half the target counts
}

// calculate PWM magnitude from position error and arm speed
int32_t motorPowerMagnitude(float error, float velocity, float kp, float kd)
{
    float power = kp * error - kd * velocity;             // position error adds power, forward progress reduces it

    if(power <= 0) return 0;                              // # IF the correction is zero or negative, let the arm coast

    if(power >= MOTOR_MAX_POWER) return MOTOR_MAX_POWER;  // # IF the correction reaches the PWM limit, use the limit
    return (int32_t)power;                                // drop the fraction for the PWM command
}
