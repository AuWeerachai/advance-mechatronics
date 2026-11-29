#include "game_stateMachine.h"
#include "game_framework.h"
#include "game_services.h"
#include "config_sensor.h"
#include "config_output.h"
#include "sensors.h"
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
static uint32_t previousSampleTime;
static uint32_t previousSampleInRange;


static void resetCycle(void);
static void startCycle(uint32_t now);
static uint32_t checkBallAtTarget(uint32_t distance);
static void accumulateHoldingTime(uint32_t distance, uint32_t sampleTime);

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
}

enum GameState readGameState(void)
{
    return gameState;
}
enum RoundState readCycleState(void)
{
    return roundState;
}

static void resetGame(enum GameResult result)
{
    clearEvent();
    resetPumpStateMachine();
    roundState = ROUND_INACTIVE;
    stopGameTimers();
    target.activeLED = targetLED_OFF;
    stopGame(result);
    gameState = WELCOME;
    resetStartButton();
}

void runGameStateMachine(struct Event event)
{
    switch(gameState)
    {
        case WELCOME:
            switch(event.type)
            {
                case START_BUTTON_PRESSED:
                    if(readGameStatus()->motorAtEnd == 0)
                    {
                        clearEvent();
                        resetPumpStateMachine();
                        startGame();
                        resetCycle();
                        startCycle(readTimer2());
                        startGameTimers();
                        gameState = PLAYING;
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

        case PLAYING:
            switch(event.type)
            {
                case GAME_TIMEOUT:
                    resetGame(FAILED_TIME);
                    break;
                case STOP_REQUESTED:
                    resetGame(STOPPED);
                    break;
                case QUEUE_OVERFLOW:
                    resetGame(EVENT_QUEUE_ERROR);
                    break;
                case MOTOR_END_CHANGED:
                    if(event.value != 0)
                    {
                        resetGame(FAILED_TIME);
                    }
                    break;
                case ROUND_FAILED:
                    resetGame((enum GameResult)event.value);
                    break;
                case ROUND_PASSED:
                    target.roundsPassed = target.roundsPassed + 1;
                    if(readTargetCurrent()->roundsPassed >= TARGET_ROUND_COUNT)
                    {
                        resetGame(WON);
                    }
                    else
                    {
                        startCycle(readTimer2());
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
                case AIR_DECAY_TIMEOUT:
                    decayAir(event.value);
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
                if(checkBallAtTarget(event.value) != 0)
                {
                    target.holdingStartTime = target.repositionStartTime + TARGET_REPOSITION_US;
                    target.timeInRange = 0;
                    previousSampleTime = event.time;
                    previousSampleInRange = 1; // Ball passed the reposition check.
                    startRoundTimer(HOLDING_TIMEOUT, target.holdingStartTime, TARGET_HOLD_US);
                    roundState = HOLDING;
                }
                else
                {
                    roundState = ROUND_INACTIVE;
                    queEvent(ROUND_FAILED, FAILED_REPOSITION);
                }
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
                    queEvent(ROUND_FAILED, FAILED_HOLD);
                }
            }
            break;
        case ROUND_INACTIVE:
        default:
            break; // Await the game machine's next-cycle or end-game action.
    }
}

void runPumpStateMachine(struct Event event)
{
    if(gameState != PLAYING)
    {
        return;
    }
    switch(pumpState)
    {
        case PUMP_WAIT_FOR_MINIMUM:
            if(event.type == LEVER_REACHED_MINIMUM)
            {
                pumpState = PUMP_WAIT_FOR_MAXIMUM;
            }
            break;
        case PUMP_WAIT_FOR_MAXIMUM:
            if(event.type == LEVER_REACHED_MAXIMUM)
            {
                pumpState = PUMP_WAIT_FOR_RETURN;
            }
            break;
        case PUMP_WAIT_FOR_RETURN:
            if(event.type == LEVER_REACHED_MINIMUM)
            {
                queEvent(PUMP_COMPLETE, 0);
                pumpState = PUMP_WAIT_FOR_MAXIMUM;
            }
            break;
        default:
            resetPumpStateMachine();
            break;
    }
    // Events not accepted by the current pump state are ignored.
}

// Target selection, distance checks and holding-time calculations.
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

static void startCycle(uint32_t now)
{
    uint32_t randomValue;
    uint32_t index;

    randomValue = now + readHandSensor() + readLeverSensor();
    if(target.activeLED == targetLED_OFF)
    {
        // First cycle: choose from all three LEDs.
        index = randomValue % TARGET_LED_COUNT;
    }
    else
    {
        // Choose between the two remaining LEDs, skipping the current LED's index.
        index = randomValue % (TARGET_LED_COUNT - 1);
        if(index >= (uint32_t)target.activeLED - 1)
        {
            index = index + 1;
        }
    }
    target.activeLED = (enum TargetLED)(index + 1);
    target.distance = targetDistances[index];
    target.roundNumber = target.roundNumber + 1;
    target.repositionStartTime = now;
    target.timeInRange = 0;
    previousSampleInRange = 0;
    startRoundTimer(REPOSITION_TIMEOUT, now, TARGET_REPOSITION_US);
    roundState = REPOSITIONING;
}

static uint32_t checkBallAtTarget(uint32_t distance)
{
    uint32_t error;

    if(distance == 0 || target.activeLED == targetLED_OFF)
    {
        return 0; // Invalid sensor readings cannot satisfy a target.
    }
    if(distance >= target.distance)
    {
        error = distance - target.distance;
    }
    else
    {
        error = target.distance - distance;
    }
    return error <= TARGET_TOLERANCE_CM;
}

static void accumulateHoldingTime(uint32_t distance, uint32_t sampleTime)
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
    previousSampleInRange = checkBallAtTarget(distance);
}
