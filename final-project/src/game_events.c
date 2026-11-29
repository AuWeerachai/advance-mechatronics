#include "config_output.h"
#include "config_sensor.h"
#include "game_events.h"
#include "game_framework.h"
#include "game_config.h"
#include "sensors.h"
#include "serial.h"
#include "game_stateMachine.h"
#include "stm32f446xx_timer_mort.h"

enum LeverRegion
{
    LEVER_UNKNOWN,
    LEVER_MINIMUM,
    LEVER_MIDDLE,
    LEVER_MAXIMUM
};

static enum LeverRegion previousLeverRegion;
static uint32_t previousHandDistance;
static uint32_t buttonCandidate;
static uint32_t buttonCandidateTime;
static uint32_t buttonArmed;
static uint32_t previousMotorHome;
static uint32_t previousMotorEnd;
static uint32_t previousSensorTime;
static uint32_t previousStatusTime;
static uint32_t gameTimerRunning;
static uint32_t previousAirTime;
static uint32_t roundTimerRunning;
static uint32_t roundTimerStart;
static uint32_t roundTimerDuration;
static enum EventType roundTimeoutEvent;

void resetStartButton(void)
{
    buttonCandidate = 2; // Neither pressed nor released: wait for a fresh input.
    buttonCandidateTime = readTimer2();
    buttonArmed = 0; // Require a stable release before accepting a press.
}

void resetLeverChecker(void)
{
    // Report the present lever position again when pump tracking resets.
    previousLeverRegion = LEVER_UNKNOWN;
}

void refreshSensors(void)
{
    // Resend motor sensor levels after clearing the queue.
    previousMotorHome = 2;
    previousMotorEnd = 2;
    resetLeverChecker();
}

void initEvents(void)
{
    uint32_t now;

    now = readTimer2();
    previousHandDistance = 0;
    resetBallFilter();
    resetStartButton();
    previousMotorHome = 2; // Neither 0 nor 1: report initial sensor levels once.
    previousMotorEnd = 2;
    previousSensorTime = now;
    previousStatusTime = now;
    gameTimerRunning = 0;
    roundTimerRunning = 0;
    resetLeverChecker();
}

void startGameTimers(void)
{
    previousAirTime = readTimer2();
    gameTimerRunning = 1;
}

void stopGameTimers(void)
{
    gameTimerRunning = 0;
    roundTimerRunning = 0;
}

void startRoundTimer(enum EventType event, uint32_t startTime, uint32_t duration)
{
    roundTimeoutEvent = event;
    roundTimerStart = startTime;
    roundTimerDuration = duration;
    roundTimerRunning = 1;
}

static void checkTimers(uint32_t now)
{
    uint32_t seconds;
    uint32_t ballTarget;

    if(roundTimerRunning != 0 && now - roundTimerStart >= roundTimerDuration)
    {
        ballTarget = readBallTarget();
        if(roundTimeoutEvent == REPOSITION_TIMEOUT
           && now - roundTimerStart - roundTimerDuration > BALL_SAMPLE_MAX_GAP_US)
        {
            // A delayed check cannot establish the ball's position at the deadline.
            ballTarget = 0;
        }
        if(queEvent(roundTimeoutEvent, ballTarget) != 0)
        {
            roundTimerRunning = 0;
        }
    }
    if(gameTimerRunning != 0)
    {
        seconds = (now - previousAirTime) / 1000000;
        if(seconds != 0 && queEvent(AIR_DECAY_TIMEOUT, seconds) != 0)
        {
            previousAirTime = previousAirTime + seconds * 1000000;
        }
    }

    if(now - previousStatusTime >= STATUS_PRINT_INTERVAL_US)
    {
        if(queEvent(STATUS_TIMEOUT, 0) != 0)
        {
            previousStatusTime = now;
        }
    }
}

static void checkClockPosition(void)
{
    uint32_t home;
    uint32_t end;

    home = readClockStart() == MOTOR_SENSOR_BLOCKED;
    end = readClockEnd() == MOTOR_SENSOR_BLOCKED;
    if(home != previousMotorHome && queEvent(MOTOR_HOME_CHANGED, home) != 0)
    {
        previousMotorHome = home;
    }
    if(end != previousMotorEnd && queEvent(MOTOR_END_CHANGED, end) != 0)
    {
        previousMotorEnd = end;
    }
}

static void checkStartButton(uint32_t now)
{
    uint32_t pressed;

    pressed = readStartButton(); // 1 = pressed, 0 = released.
    if(pressed != buttonCandidate)
    {
        buttonCandidate = pressed;
        buttonCandidateTime = now; // Every bounce restarts the stable-time check.
        return;
    }
    if(now - buttonCandidateTime < START_BUTTON_DEBOUNCE_US)
    {
        return; // Main keeps processing other events; no delay or waiting loop.
    }

    if(pressed == 0)
    {
        buttonArmed = 1;
    }
    else if(buttonArmed != 0)
    {
        if(queEvent(START_BUTTON_PRESSED, 0) != 0)
        {
            buttonArmed = 0; // Holding the button cannot post a second press.
        }
    }
}

static void checkHandHeight(void)
{
    uint32_t distance;
    enum EventType event;

    distance = calculateSharpDistanceCm(readHandSensor());
    if(distance == previousHandDistance)
    {
        return;
    }
    event = HAND_CHANGED;
    if(distance == 0)
    {
        event = HAND_REMOVED;
    }
    else if(previousHandDistance == 0)
    {
        event = HAND_PRESENT;
    }
    if(queEvent(event, distance) != 0)
    {
        previousHandDistance = distance;
    }
}

static void checkBallHeight(void)
{
    // A new timed sample is an event even if the measured distance is unchanged.
    queEvent(BALL_SAMPLE_READY, updateBallFilter(readBallSensor()));
}

static void checkLeverValue(void)
{
    uint32_t reading;
    enum LeverRegion region;

    reading = readLeverSensor();
    region = LEVER_MIDDLE;
    if(reading < PUMP_LOW_ADC)
    {
        region = LEVER_MINIMUM;
    }
    else if(reading >= PUMP_HIGH_ADC)
    {
        region = LEVER_MAXIMUM;
    }
    if(region == previousLeverRegion)
    {
        return;
    }

    if(region == LEVER_MINIMUM)
    {
        if(queEvent(LEVER_REACHED_MINIMUM, 0) == 0)
        {
            return;
        }
    }
    else if(region == LEVER_MAXIMUM)
    {
        if(queEvent(LEVER_REACHED_MAXIMUM, 0) == 0)
        {
            return;
        }
    }
    previousLeverRegion = region;
}

static void checkSerial(void)
{
    char command;

    if(readSerialCharacter(&command) == 0)
    {
        return;
    }
    switch(command)
    {
        case 'h':
            if(readGameState() == WELCOME)
            {
                queEvent(START_BUTTON_PRESSED, 0); // Simulate an accepted button press.
            }
            break;
        case 'p':
            queEvent(PUMP_COMPLETE, 0);
            break;
        case 't':
            queEvent(GAME_TIMEOUT, 0);
            break;
        case 'x':
            queEvent(STOP_REQUESTED, 0);
            break;
        case '?':
            queEvent(HELP_REQUESTED, 0);
            break;
        default:
            break; // Ignore line endings and unrecognized characters.
    }
}

void checkEvents(void)
{
    uint32_t now;

    now = readTimer2();
    checkClockPosition();
    if(readGameState() == WELCOME)
    {
        checkStartButton(now); // Do not read or debounce the button during play.
    }
    if(now - previousSensorTime >= SENSOR_CHECK_INTERVAL_US)
    {
        if(now - previousSensorTime > BALL_SAMPLE_MAX_GAP_US)
        {
            resetBallFilter(); // Require fresh confirmation after a sampling gap.
        }
        previousSensorTime = now;
        checkHandHeight();
        checkBallHeight();
        checkLeverValue();
    }
    checkTimers(now);
    checkFanRPMEvent();
    checkSerial();
}
