// pull in config, sensors, framework and timer headers
#include "config_output.h"
#include "config_sensor.h"
#include "ball_height_control.h"
#include "game_events.h"
#include "game_framework.h"
#include "game_config.h"
#include "sensors.h"
#include "serial.h"
#include "game_stateMachine.h"
#include "stm32f446xx_timer_mort.h"

// last lever limit we reported
static enum EventType previousLeverLimit;
// last hand distance we posted
static uint32_t previousHandDistance;
// how many good hand readings in a row
static uint32_t validHandSamples;
// start button debounce state
static uint32_t buttonCandidate;
static uint32_t buttonCandidateTime;
static uint32_t buttonArmed;
// last clock-arm home/end sensor levels
static uint32_t previousMotorHome;
static uint32_t previousMotorEnd;
// last time we ran each periodic check
static uint32_t previousSensorTime;
static uint32_t previousHeightTime;
static uint32_t previousMotorTime;
static uint32_t previousStatusTime;
// round timer state: running flag, start, length, event to fire
static uint32_t roundTimerRunning;
static uint32_t roundTimerStart;
static uint32_t roundTimerDuration;
static enum EventType roundTimeoutEvent;

// reset start button debounce so it needs a fresh press
void resetStartButton(void)
{
    buttonCandidate = 2; // Neither pressed nor released: wait for a fresh input.
    // start the debounce clock from now
    buttonCandidateTime = readTimer2();
    buttonArmed = 0; // Require a stable release before accepting a press.
}

// forget the lever state so it gets reported again
void resetLeverChecker(void)
{
    // Report the present lever position again when pump tracking resets.
    previousLeverLimit = NO_EVENT;
}

// force all sensor events to be resent
void refreshSensors(void)
{
    // Resend motor sensor levels after clearing the queue.
    previousMotorHome = 2;
    previousMotorEnd = 2;
    previousHandDistance = UINT32_MAX; // Repost hand status after the game clears its event queue.
    // lever gets re-reported too
    resetLeverChecker();
}

// set up all the event checker state at boot
void initEvents(void)
{
    // current timer2 time
    uint32_t now;

    // grab the time once for all the timestamps
    now = readTimer2();
    // no hand seen yet
    previousHandDistance = 0;
    // hand confirmation counter starts at zero
    validHandSamples = 0;
    // clear the ball height filter
    resetBallFilter();
    // start button needs a clean release first
    resetStartButton();
    previousMotorHome = 2; // Neither 0 nor 1: report initial sensor levels once.
    // same for the end sensor
    previousMotorEnd = 2;
    // start all the periodic timers from now
    previousSensorTime = now;
    previousHeightTime = now;
    previousMotorTime = now;
    previousStatusTime = now;
    // no round timer yet
    roundTimerRunning = 0;
    // lever reports fresh
    resetLeverChecker();
}

// kill the round timer
void stopRoundTimer(void)
{
    // mark the round timer as off
    roundTimerRunning = 0;
}

// arm the round timer to fire an event after duration
void startRoundTimer(enum EventType event, uint32_t startTime, uint32_t duration)
{
    // remember which event to fire, when we started, how long
    roundTimeoutEvent = event;
    roundTimerStart = startTime;
    roundTimerDuration = duration;
    // and turn it on
    roundTimerRunning = 1;
}

// fire round timeout and status print events when due
static void checkTimers(uint32_t now)
{
    // which target the ball is in at the deadline
    uint32_t ballTarget;

    // round timer running and time's up?
    if(roundTimerRunning != 0 && now - roundTimerStart >= roundTimerDuration)
    {
        // see which target the ball is at right now
        ballTarget = readBallTarget();
        // reposition check ran way late, can't trust the ball reading
        if(roundTimeoutEvent == REPOSITION_TIMEOUT
           && now - roundTimerStart - roundTimerDuration > BALL_SAMPLE_MAX_GAP_US)
        {
            // A delayed check cannot establish the ball's position at the deadline.
            ballTarget = 0;
        }
        // post the timeout, stop the timer only if it got queued
        if(queEvent(roundTimeoutEvent, ballTarget) != 0)
        {
            // done, turn the timer off
            roundTimerRunning = 0;
        }
    }
    // time for a status print?
    if(now - previousStatusTime >= STATUS_PRINT_INTERVAL_US)
    {
        // queue status event, reset clock if it went through
        if(queEvent(STATUS_TIMEOUT, 0) != 0)
        {
            // next print counts from now
            previousStatusTime = now;
        }
    }
}

// post events when clock-arm home/end sensors change
static void checkClockPosition(void)
{
    // 1 if each sensor is blocked
    uint32_t home;
    uint32_t end;

    // read both limit sensors as blocked or not
    home = readClockStart() == MOTOR_SENSOR_BLOCKED;
    end = readClockEnd() == MOTOR_SENSOR_BLOCKED;
    // home changed: post it, save only if queued
    if(home != previousMotorHome && queEvent(MOTOR_HOME_CHANGED, home) != 0)
    {
        // remember the new home level
        previousMotorHome = home;
    }
    // same deal for the end sensor
    if(end != previousMotorEnd && queEvent(MOTOR_END_CHANGED, end) != 0)
    {
        // remember the new end level
        previousMotorEnd = end;
    }
}

// debounce the start button and post a press event
static void checkStartButton(uint32_t now)
{
    // current button level
    uint32_t pressed;

    pressed = readStartButton(); // 1 = pressed, 0 = released.
    // level changed, so it's still bouncing
    if(pressed != buttonCandidate)
    {
        // track the new level
        buttonCandidate = pressed;
        buttonCandidateTime = now; // Every bounce restarts the stable-time check.
        // wait for it to settle
        return;
    }
    // not stable long enough yet
    if(now - buttonCandidateTime < START_BUTTON_DEBOUNCE_US)
    {
        return; // Main keeps processing other events; no delay or waiting loop.
    }

    // stable release arms the button
    if(pressed == 0)
    {
        // ok, next stable press counts
        buttonArmed = 1;
    }
    // stable press and we were armed
    else if(buttonArmed != 0)
    {
        // post the press, disarm once it's queued
        if(queEvent(START_BUTTON_PRESSED, 0) != 0)
        {
            buttonArmed = 0; // Holding the button cannot post a second press.
        }
    }
}

// read hand sensor in cm, 0 if too far or no hand
static uint32_t readHandCommandCm(void)
{
    // raw sharp sensor adc
    uint32_t adc = readHandSensor();
    // The game ends the command range at 64 cm, between the 60 and 65 cm measurements.
    uint32_t farLimit = SHARP_ADC_60_CM - (HAND_TOP_CM - 60U) * (SHARP_ADC_60_CM - SHARP_ADC_65_CM) / 5U;
    // past the far limit means no hand
    if(adc < farLimit) return 0;
    // convert adc to cm
    return calculateSharpDistanceCm(adc);
}

// hand distance, but only once it's been seen enough times
uint32_t readQualifiedHandDistance(void)
{
    // 0 until we have enough good samples in a row
    return validHandSamples >= HAND_REARM_SAMPLES ? readHandCommandCm() : 0;
}

// post hand present/changed/removed events
static void checkHandHeight(void)
{
    // hand distance this sample and the event to post
    uint32_t distance;
    enum EventType event;

    // read the hand in cm
    distance = readHandCommandCm();
    // no hand, restart the confirmation count
    if(distance == 0) validHandSamples = 0;
    // hand there but not confirmed yet
    else if(validHandSamples < HAND_REARM_SAMPLES)
    {
        // one more good sample
        validHandSamples++;
        // still not enough, treat as no hand
        if(validHandSamples < HAND_REARM_SAMPLES) distance = 0;
    }
    // nothing changed, nothing to post
    if(distance == previousHandDistance)
    {
        // skip
        return;
    }
    // default to a plain distance change
    event = HAND_CHANGED;
    // hand gone
    if(distance == 0)
    {
        // post removed
        event = HAND_REMOVED;
    }
    // hand just showed up
    else if(previousHandDistance == 0)
    {
        // post present
        event = HAND_PRESENT;
    }
    // post it, save the distance only if queued
    if(queEvent(event, distance) != 0)
    {
        // remember what we reported
        previousHandDistance = distance;
    }
}

// post ball sample events and the slower height update
static void checkBallHeight(uint32_t now)
{
    // A new timed sample is an event even if the measured distance is unchanged.
    queEvent(BALL_SAMPLE_READY, updateGameBallFilter(readBallSensor()));
    // time for a filtered height update?
    if(now - previousHeightTime >= HEIGHT_SAMPLE_US)
    {
        // reset the height timer
        previousHeightTime = now;
        // post filtered ball distance in mm
        queEvent(BALL_HEIGHT_READY, calculateBallDistanceMm(readFilteredBallSensor()));
    }
}

// map lever adc to a min/max limit event, or none
enum EventType leverLimit(uint32_t reading)
{
    // lever at the low end of its travel
    if(reading <= PUMP_LOW_ADC) return LEVER_REACHED_MINIMUM;
    // lever at the high end of its travel
    if(reading >= PUMP_HIGH_ADC) return LEVER_REACHED_MAXIMUM;
    // somewhere in the middle
    return NO_EVENT;
}

// post lever min/max events when the limit changes
static void checkLeverValue(void)
{
    // which limit the lever is at right now
    enum EventType limit = leverLimit(readLeverSensor());
    // same as last time, nothing to do
    if(limit == previousLeverLimit) return;
    // couldn't queue it, try again next pass
    if(limit != NO_EVENT && queEvent(limit, 0) == 0) return;
    // remember the new limit
    previousLeverLimit = limit;
}

// debug keys from serial: p, t, x, ?
static void checkSerial(void)
{
    // char read from serial
    char command;

    // nothing typed
    if(readSerialCharacter(&command) == 0)
    {
        // bail
        return;
    }
    // handle the key
    switch(command)
    {
        // p = pretend the pump finished
        case 'p':
            queEvent(PUMP_COMPLETE, 0);
            break;
        // t = force a game timeout
        case 't':
            queEvent(GAME_TIMEOUT, 0);
            break;
        // x = stop the game
        case 'x':
            queEvent(STOP_REQUESTED, 0);
            break;
        // ? = print help
        case '?':
            queEvent(HELP_REQUESTED, 0);
            break;
        // anything else
        default:
            break; // Ignore line endings and unrecognized characters.
    }
}

// main event poll, runs every loop
void checkEvents(void)
{
    // current time
    uint32_t now;

    // grab the time once
    now = readTimer2();
    // clock-arm limit sensors
    checkClockPosition();
    // in game and motor tick due?
    if(readGameState() != WELCOME && now - previousMotorTime >= MOTOR_POSITION_INTERVAL_US)
    {
        // post motor tick, reset the timer if queued
        if(queEvent(MOTOR_CONTROL_TICK, 0)) previousMotorTime = now;
    }
    // only care about the start button on the welcome screen
    if(readGameState() == WELCOME)
    {
        checkStartButton(now); // Do not read or debounce the button during play.
    }
    // time for a sensor pass?
    if(now - previousSensorTime >= SENSOR_CHECK_INTERVAL_US)
    {
        // we fell way behind on sampling
        if(now - previousSensorTime > BALL_SAMPLE_MAX_GAP_US)
        {
            // hand needs reconfirming
            validHandSamples = 0;
            resetBallFilter(); // Require fresh confirmation after a sampling gap.
        }
        // reset the sensor timer
        previousSensorTime = now;
        // hand, ball and lever checks
        checkHandHeight();
        checkBallHeight(now);
        checkLeverValue();
    }
    // round timeout and status prints
    checkTimers(now);
    // fan rpm events
    checkFanRPMEvent();
    // debug keys from serial
    checkSerial();
}
