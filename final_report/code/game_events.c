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

static enum EventType previousLeverLimit;  // last lever limit reported, NO_EVENT between limits
static uint32_t previousHandDistance;      // last hand distance reported in cm, 0 for no hand
static uint32_t validHandSamples;          // consecutive valid hand samples

static uint32_t buttonCandidate;           // button level being timed
static uint32_t buttonCandidateTime;       // when that level first appeared, in us
static uint32_t buttonArmed;               // 1 after a stable release

static uint32_t previousMotorHome;         // last reported clock START level
static uint32_t previousMotorEnd;          // last reported clock END level

static uint32_t previousSensorTime;        // last hand, ball and lever check, in us
static uint32_t previousHeightTime;        // last ball height update, in us
static uint32_t previousMotorTime;         // last queued motor tick, in us
static uint32_t previousStatusTime;        // last queued status request, in us

static uint32_t roundTimerRunning;         // 1 while a round deadline is pending
static uint32_t roundTimerStart;           // round timer start in us
static uint32_t roundTimerDuration;        // time allowed in us
static enum EventType roundTimeoutEvent;   // event to queue at the deadline

// local checks called by checkEvents()
static void checkClockPosition(void);
static void checkStartButton(uint32_t now);
static void checkHandHeight(void);
static void checkBallHeight(uint32_t now);
static void checkLeverValue(void);
static void checkTimers(uint32_t now);
static void checkSerial(void);

// reset sensor history and set the first timer timestamps
void initEvents(void)
{
    uint32_t now;
    now = readTimer2();        // use one starting time for all periodic checks

    previousHandDistance = 0;  // start with no hand present
    validHandSamples = 0;      // start the hand sample count at zero
    resetBallFilter();         // discard old ball samples

    resetStartButton();        // require a release before starting a game
    previousMotorHome = 2;     // 2 = no START reading yet
    previousMotorEnd = 2;      // 2 = no END reading yet

    previousSensorTime = now;
    previousHeightTime = now;
    previousMotorTime = now;
    previousStatusTime = now;

    roundTimerRunning = 0;     // round timer starts disabled
    resetLeverChecker();
}

// check game inputs and timers once per main loop
void checkEvents(void)
{
    uint32_t now;

    now = readTimer2();                                                                      // current time in us for this pass
    checkClockPosition();                                                                    // read the arm's START and END sensors

    if(readGameState() != WELCOME && now - previousMotorTime >= MOTOR_POSITION_INTERVAL_US)  // # IF the game is outside WELCOME and a motor update is due
    {
        if(queEvent(MOTOR_CONTROL_TICK, 0)) previousMotorTime = now;                         // # IF the tick was queued, start the next motor interval
    }

    if(readGameState() == WELCOME)                                                           // # IF the game is waiting at WELCOME
    {
        checkStartButton(now);                                                               // look for a debounced start press
    }

    if(now - previousSensorTime >= SENSOR_CHECK_INTERVAL_US)                                 // # IF the next sensor sample is due
    {
        if(now - previousSensorTime > BALL_SAMPLE_MAX_GAP_US)                                // # IF the gap since the last sample was too long
        {
            validHandSamples = 0;                                                            // require fresh hand readings
            resetBallFilter();                                                               // discard ball samples from before the gap
        }

        previousSensorTime = now;
        checkHandHeight();                                                                   // check for a change in hand distance
        checkBallHeight(now);                                                                // read the ball position
        checkLeverValue();                                                                   // check for minimum or maximum lever travel
    }

    checkTimers(now);                                                                        // check round and status timers
    checkFanRPMEvent();                                                                      // check for a fan speed update
    checkSerial();                                                                           // check for a serial command
}

// clear saved input readings so the next check reports them again
void refreshSensors(void)
{
    previousMotorHome = 2;              // 2 forces a fresh START reading to be reported
    previousMotorEnd = 2;               // 2 forces a fresh END reading to be reported
    previousHandDistance = UINT32_MAX;  // report the next hand reading, including no hand
    resetLeverChecker();                // let the pump report its current endpoint
}

// check whether the clock arm blocked or cleared START or END
static void checkClockPosition(void)
{
    uint32_t home;
    uint32_t end;

    home = readClockStart() == MOTOR_SENSOR_BLOCKED;                          // 1 when the arm blocks START
    end = readClockEnd() == MOTOR_SENSOR_BLOCKED;                             // 1 when the arm blocks END

    if(home != previousMotorHome && queEvent(MOTOR_HOME_CHANGED, home) != 0)  // # IF START changed and the queue accepted its new level
    {
        previousMotorHome = home;                                             // save the queued START level
    }

    if(end != previousMotorEnd && queEvent(MOTOR_END_CHANGED, end) != 0)      // # IF END changed and the queue accepted its new level
    {
        previousMotorEnd = end;                                               // save the queued END level
    }
}

// reset the start button reading and debounce time
void resetStartButton(void)
{
    buttonCandidate = 2;                 // 2 = no reading yet (0 = released, 1 = pressed)
    buttonCandidateTime = readTimer2();  // save the reset time in us
    buttonArmed = 0;                     // require a release before the next press
}

// check for a start press held steady for 30 ms
static void checkStartButton(uint32_t now)
{
    uint32_t pressed;

    pressed = readStartButton();                              // 1 = pressed, 0 = released

    if(pressed != buttonCandidate)                            // # IF the button reading differs from the saved level
    {
        buttonCandidate = pressed;                            // save the new button level
        buttonCandidateTime = now;                            // restart debounce timing
        return;                                               // check again next pass
    }

    if(now - buttonCandidateTime < START_BUTTON_DEBOUNCE_US)  // # IF the debounce interval has not elapsed
    {
        return;                                               // wait for a stable reading on a later pass
    }

    if(pressed == 0)                                          // # IF the release is stable
    {
        buttonArmed = 1;                                      // enable the next start press
    }
    else if(buttonArmed != 0)                                 // # IF the button is pressed after a confirmed release
    {
        if(queEvent(START_BUTTON_PRESSED, 0) != 0)            // # IF the start press was queued
        {
            buttonArmed = 0;                                  // block repeat presses until release
        }
    }
}

// read hand distance in cm, return 0 outside the usable range
static uint32_t readHandCommandCm(void)
{
    uint32_t adc = readHandSensor();
    uint32_t farLimit = SHARP_ADC_60_CM - (HAND_TOP_CM - 60) * (SHARP_ADC_60_CM - SHARP_ADC_65_CM) / 5;  // interpolate the far cutoff from the 60 and 65 cm readings

    if(adc < farLimit) return 0;                                                                         // # IF the hand is beyond the cutoff, report no hand

    return calculateSharpDistanceCm(adc);                                                                // convert the reading using the hand sensor calibration
}

// check whether the hand appeared, moved or left sensor range
static void checkHandHeight(void)
{
    uint32_t distance;
    enum EventType event;

    distance = readHandCommandCm();

    if(distance == 0) validHandSamples = 0;                      // # IF the hand is out of range, start the sample count over
    else if(validHandSamples < HAND_REARM_SAMPLES)               // # IF hand detection needs more samples
    {
        validHandSamples++;                                      // count this good sample
        if(validHandSamples < HAND_REARM_SAMPLES) distance = 0;  // # IF unconfirmed, use 0 for this sample
    }

    if(distance == previousHandDistance)                         // # IF this distance matches the last one reported
    {
        return;                                                  // keep the last reported distance
    }

    event = HAND_CHANGED;                                        // default event for a change in distance

    if(distance == 0)                                            // # IF this reading shows no hand
    {
        event = HAND_REMOVED;                                    // tell the game the hand is absent
    }
    else if(previousHandDistance == 0)                           // # IF the last distance was zero and the new one is valid
    {
        event = HAND_PRESENT;                                    // tell the game a hand has appeared
    }

    if(queEvent(event, distance) != 0)                           // # IF the queue accepts the event and its distance
    {
        previousHandDistance = distance;                         // use this distance for the next comparison
    }
}

// read hand distance after consecutive valid samples
uint32_t readQualifiedHandDistance(void)
{
    return validHandSamples >= HAND_REARM_SAMPLES ? readHandCommandCm() : 0;  // 0 for an unconfirmed or out-of-range hand
}

// read the ball sensor for target scoring and height control
static void checkBallHeight(uint32_t now)
{
    queEvent(BALL_SAMPLE_READY, updateGameBallFilter(readBallSensor()));                 // send the ball's LED number for hold timing

    if(now - previousHeightTime >= HEIGHT_SAMPLE_US)                                     // # IF a height control update is due
    {
        previousHeightTime = now;                                                        // start the next height interval here
        queEvent(BALL_HEIGHT_READY, calculateBallDistanceMm(readFilteredBallSensor()));  // send filtered distance in mm to the height controller
    }
}

// reset the saved pump lever position
void resetLeverChecker(void)
{
    previousLeverLimit = NO_EVENT;  // clear the saved lever limit
}

// check whether the lever ADC is at minimum, maximum or between limits
enum EventType leverLimit(uint32_t reading)
{
    if(reading <= PUMP_LOW_ADC) return LEVER_REACHED_MINIMUM;   // # IF the lever reaches the low threshold, report minimum

    if(reading >= PUMP_HIGH_ADC) return LEVER_REACHED_MAXIMUM;  // # IF the lever reaches the high threshold, report maximum

    return NO_EVENT;                                            // between limits, no endpoint reached
}

// check whether the pump lever reached either end of its travel
static void checkLeverValue(void)
{
    enum EventType limit = leverLimit(readLeverSensor());

    if(limit == previousLeverLimit) return;                   // # IF the lever stayed in the same region, skip this reading

    if(limit != NO_EVENT && queEvent(limit, 0) == 0) return;  // # IF the queue is full, retry on the next reading

    previousLeverLimit = limit;                               // save the lever region for the next check
}

// start timing the reposition or hold period
void startRoundTimer(enum EventType event, uint32_t startTime, uint32_t duration)
{
    roundTimeoutEvent = event;      // timeout to send when this period ends
    roundTimerStart = startTime;    // start time in us
    roundTimerDuration = duration;  // period length in us
    roundTimerRunning = 1;          // mark the timer running
}

// cancel the pending round timeout
void stopRoundTimer(void)
{
    roundTimerRunning = 0;  // disable the round timer
}

// check if the round timer expired or a status print is due
static void checkTimers(uint32_t now)
{
    uint32_t ballTarget;

    if(roundTimerRunning != 0 && now - roundTimerStart >= roundTimerDuration)  // # IF the active round timer has expired
    {
        ballTarget = readBallTarget();                                         // read ball position: 0 none, 1 top, 2 middle, 3 bottom

        if(roundTimeoutEvent == REPOSITION_TIMEOUT                             // # IF the reposition reading came too late
           && now - roundTimerStart - roundTimerDuration > BALL_SAMPLE_MAX_GAP_US)
        {
            ballTarget = 0;                                                    // use 0 because the deadline position is unknown
        }

        if(queEvent(roundTimeoutEvent, ballTarget) != 0)                       // # IF the round timeout was queued
        {
            roundTimerRunning = 0;                                             // disable the timer so this timeout fires once
        }
    }

    if(now - previousStatusTime >= STATUS_PRINT_INTERVAL_US)                   // # IF the next status report is due
    {
        if(queEvent(STATUS_TIMEOUT, 0) != 0)                                   // # IF the status print request was queued
        {
            previousStatusTime = now;                                          // save this print request time in us
        }
    }
}

// read one serial key and select its game command
static void checkSerial(void)
{
    char command;

    if(readSerialCharacter(&command) == 0)  // # IF there is no serial character to read
    {
        return;                             // skip the serial command check this pass
    }

    switch(command)
    {
        case 'p':
            queEvent(PUMP_COMPLETE, 0);     // simulate one completed pump stroke
            break;
        case 't':
            queEvent(GAME_TIMEOUT, 0);      // simulate the game timer expiring
            break;
        case 'x':
            queEvent(STOP_REQUESTED, 0);    // ask the game to stop
            break;
        case '?':
            queEvent(HELP_REQUESTED, 0);    // ask for the command list
            break;
        default:
            break;                          // ignore line endings and unknown keys
    }
}
