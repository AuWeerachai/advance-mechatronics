#include "game_stateMachine.h"
#include "game_framework.h"
#include "game_services.h"
#include "config_sensor.h"
#include "config_output.h"
#include "sensors.h"
#include "motor_position.h"
#include "stm32f446xx_timer_mort.h"
#include "game_config.h"

static enum GameState gameState;
static enum PumpState pumpState;
static enum RoundState roundState;

static const uint32_t targetDistances[TARGET_LED_COUNT] =
{
    TARGET_LED_1_DISTANCE_CM,
    TARGET_LED_2_DISTANCE_CM,
    TARGET_LED_3_DISTANCE_CM
};

static struct TargetStatus target;
static uint32_t ledOrderChoice; // Row of ledOrders (random LED order) used this game, 0-5.
static uint32_t previousSampleTime;
static uint32_t previousSampleInRange;


static void resetCycle(void);
static void startCycle(uint32_t now);
static void enterHoming(void);
static uint32_t checkBallAtTarget(uint32_t ballTarget);
static void accumulateHoldingTime(uint32_t ballTarget, uint32_t sampleTime);

void resetPumpStateMachine(void)
{
    pumpState = PUMP_WAIT_FOR_MINIMUM;
    resetLeverChecker();
}

void initAllStateMachines(void)
{
    resetCycle();
    gameState = WELCOME;
    roundState = ROUND_INACTIVE;
    resetPumpStateMachine();
    // Power-up: send the clock arm home right away, so the first START press starts a game.
    if(readClockStart() != MOTOR_SENSOR_BLOCKED)
    {
        enterHoming();
    }
}

enum GameState readGameState(void)
{
    return gameState;
}
enum RoundState readCycleState(void)
{
    return roundState;
}

static void enterHoming(void)
{
    gameState = HOMING;
    startHoming();
}

static void resetGame(enum GameResult result)
{
    clearEvent();
    resetPumpStateMachine();
    roundState = ROUND_INACTIVE;
    stopRoundTimer();
    target.activeLED = targetLED_OFF;
    resetBallFilter();
    stopGame(result);
    gameState = WELCOME;
    resetStartButton();
    // After any game end (win, lose, stop or error), send the arm home automatically,
    // unless the motor reported a fault.
    if(!readGameStatus()->motorFault && readClockStart() != MOTOR_SENSOR_BLOCKED)
        enterHoming();
}

void runGameStateMachine(struct Event event)
{
    switch(gameState)
    {
        case WELCOME:
            switch(event.type)
            {
                case START_BUTTON_PRESSED:
                    if(readClockStart() == MOTOR_SENSOR_BLOCKED && readClockEnd() != MOTOR_SENSOR_BLOCKED)
                    {
                        // Spin the fan up first; the game starts when it reaches speed.
                        clearEvent();
                        resetPumpStateMachine();
                        startSpoolUp();
                        gameState = SPOOLING;
                    }
                    else if(readClockStart() != MOTOR_SENSOR_BLOCKED)
                    {
                        enterHoming();
                    }
                    break;
                case STOP_REQUESTED:
                    resetGame(STOPPED);
                    break;
                case QUEUE_OVERFLOW:
                    resetGame(EVENT_QUEUE_ERROR);
                    break;
                default:
                    break; // Ignore play events while waiting for a button press.
            }
            break;

        case SPOOLING:
            if(event.type == FAN_SPOOLED)
            {
                // Fan is at speed and the ball is bobbing: start the game now
                // (air LEDs on, round timers, air drain and clock arm).
                uint32_t now = readTimer2();
                // Random LED order: the time in ms is unpredictable (START press and
                // fan spool time vary), so its remainder after dividing by 6 picks a row.
                ledOrderChoice = (now / 1000) % 6;
                startGame(now);
                resetCycle();
                startCycle(now);
                gameState = PLAYING;
            }
            else if(event.type == FAN_SPOOL_FAILED || event.type == STOP_REQUESTED) resetGame(STOPPED);
            else if(event.type == QUEUE_OVERFLOW) resetGame(EVENT_QUEUE_ERROR);
            break;

        case HOMING:
            if((event.type == MOTOR_HOME_CHANGED && event.value) || event.type == MOTOR_FAULT)
            {
                stopClockArm();
                gameState = WELCOME;
                resetStartButton();
            }
            else if(event.type == STOP_REQUESTED) resetGame(STOPPED);
            else if(event.type == QUEUE_OVERFLOW) resetGame(EVENT_QUEUE_ERROR);
            break;

        case PLAYING:
            switch(event.type)
            {
                case STOP_REQUESTED:
                    resetGame(STOPPED);
                    break;
                case QUEUE_OVERFLOW:
                    resetGame(EVENT_QUEUE_ERROR);
                    break;
                case MOTOR_FAULT:
                case GAME_TIMEOUT:
                    stopClockArm();
                    break;
                case MOTOR_END_CHANGED:
                    if(event.value) stopClockArm();
                    break;
                case ROUND_PASSED:
                case ROUND_FAILED:
                    if(event.type == ROUND_PASSED) target.roundsPassed++;
                    if(target.roundNumber == TARGET_ROUND_COUNT)
                    {
                        resetGame(target.roundsPassed >= CAPTURES_TO_WIN ? WON : LOST);
                    }
                    else
                    {
                        startCycle(target.holdingStartTime + TARGET_HOLD_US);
                    }
                    break;
                case PUMP_COMPLETE:
                    addAir();
                    break;
                case HAND_PRESENT:
                case HAND_CHANGED:
                    updateFan(event.value);
                    break;
                case HAND_REMOVED:
                    updateFan(0);
                    break;
                default:
                    break; // Other events belong to their services or the cycle machine.
            }
            break;
        default:
            resetGame(EVENT_QUEUE_ERROR);
            break;
    }
}

void runCycleStateMachine(struct Event event)
{
    if(gameState != PLAYING)
    {
        return;
    }
    switch(roundState)
    {
        case REPOSITIONING:
            // Entering the range early does not shorten the reposition period.
            if(event.type == REPOSITION_TIMEOUT)
            {
                target.holdingStartTime = target.repositionStartTime + TARGET_REPOSITION_US;
                target.timeInRange = 0;
                previousSampleTime = event.time;
                previousSampleInRange = checkBallAtTarget(event.value);
                startRoundTimer(HOLDING_TIMEOUT, target.holdingStartTime, TARGET_HOLD_US);
                roundState = HOLDING;
            }
            break;
        case HOLDING:
            if(event.type == BALL_SAMPLE_READY)
            {
                accumulateHoldingTime(event.value, event.time);
            }
            else if(event.type == HOLDING_TIMEOUT)
            {
                accumulateHoldingTime(event.value, event.time);
                roundState = ROUND_INACTIVE;
                if(target.timeInRange >= TARGET_REQUIRED_TIME_US)
                {
                    queEvent(ROUND_PASSED, 0);
                }
                else
                {
                    queEvent(ROUND_FAILED, 0);
                }
            }
            break;
        case ROUND_INACTIVE:
        default:
            break; // Await the game machine's next-cycle or end-game action.
    }
}

// Return 1 once, when the lever completes minimum -> maximum -> minimum.
uint32_t advancePumpStroke(enum PumpState *state, enum EventType limit)
{
    switch(*state)
    {
        case PUMP_WAIT_FOR_MINIMUM:
            if(limit == LEVER_REACHED_MINIMUM) *state = PUMP_WAIT_FOR_MAXIMUM;
            break;
        case PUMP_WAIT_FOR_MAXIMUM:
            if(limit == LEVER_REACHED_MAXIMUM) *state = PUMP_WAIT_FOR_RETURN;
            break;
        case PUMP_WAIT_FOR_RETURN:
            if(limit == LEVER_REACHED_MINIMUM)
            {
                *state = PUMP_WAIT_FOR_MAXIMUM;
                return 1;
            }
            break;
    }
    return 0;
}

void runPumpStateMachine(struct Event event)
{
    if(gameState == PLAYING && advancePumpStroke(&pumpState, event.type))
    {
        queEvent(PUMP_COMPLETE, 0);
    }
}

// Target selection, filtered ADC-band checks and holding-time calculations.
static void resetCycle(void)
{
    target.roundNumber = 0;
    target.roundsPassed = 0;
    target.activeLED = targetLED_OFF;
    target.distance = 0;
    target.repositionStartTime = 0;
    target.holdingStartTime = 0;
    target.timeInRange = 0;
    previousSampleTime = 0;
    previousSampleInRange = 0;
}

const struct TargetStatus * readTargetCurrent(void)
{
    return &target;
}

// All 6 possible orders of the 3 target LEDs. One is picked at random for each game.
static const enum TargetLED ledOrders[6][3] = {
    {targetLED_1, targetLED_2, targetLED_3},
    {targetLED_1, targetLED_3, targetLED_2},
    {targetLED_2, targetLED_1, targetLED_3},
    {targetLED_2, targetLED_3, targetLED_1},
    {targetLED_3, targetLED_1, targetLED_2},
    {targetLED_3, targetLED_2, targetLED_1}
};
static void startCycle(uint32_t now)
{
    resetBallFilter();
    target.activeLED = ledOrders[ledOrderChoice][target.roundNumber];
    showTarget(target.activeLED);
    target.distance = targetDistances[target.activeLED - 1];
    target.roundNumber = target.roundNumber + 1;
    target.repositionStartTime = now;
    target.timeInRange = 0;
    previousSampleInRange = 0;
    startRoundTimer(REPOSITION_TIMEOUT, now, TARGET_REPOSITION_US);
    roundState = REPOSITIONING;
}

static uint32_t checkBallAtTarget(uint32_t ballTarget)
{
    // Only the selected target's confirmed ADC band counts.
    return target.activeLED != targetLED_OFF && ballTarget == (uint32_t)target.activeLED;
}

static void accumulateHoldingTime(uint32_t ballTarget, uint32_t sampleTime)
{
    uint32_t previousElapsed;
    uint32_t currentElapsed;
    uint32_t sampleGap;

    previousElapsed = previousSampleTime - target.holdingStartTime;
    currentElapsed = sampleTime - target.holdingStartTime;
    sampleGap = sampleTime - previousSampleTime;
    if(currentElapsed > TARGET_HOLD_US)
    {
        currentElapsed = TARGET_HOLD_US;
    }

    // The previous sample describes the interval until this sample.
    // Do not award unobserved time if sampling was delayed or stopped.
    if(previousSampleInRange != 0 && sampleGap <= BALL_SAMPLE_MAX_GAP_US
       && previousElapsed < TARGET_HOLD_US && currentElapsed >= previousElapsed)
    {
        target.timeInRange = target.timeInRange + currentElapsed - previousElapsed;
    }
    previousSampleTime = sampleTime;
    previousSampleInRange = checkBallAtTarget(ballTarget);
}
