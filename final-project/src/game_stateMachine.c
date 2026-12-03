#include "game_stateMachine.h"
#include "game_framework.h"
#include "game_services.h"
#include "config_sensor.h"
#include "config_output.h"
#include "sensors.h"
#include "clock_control.h"
#include "stm32f446xx_timer_mort.h"
#include "game_config.h"

static enum GameState gameState;    // overall game state
static enum PumpState pumpState;    // next lever position needed for a full stroke
static enum RoundState roundState;  // current target round phase

static const uint32_t targetDistances[TARGET_LED_COUNT] =
{
    TARGET_LED_1_DISTANCE_CM,  // LED 1, top
    TARGET_LED_2_DISTANCE_CM,  // LED 2, middle
    TARGET_LED_3_DISTANCE_CM   // LED 3, bottom
};

// one LED order per row, each target used once
static const enum TargetLED ledOrders[6][3] = {
    {targetLED_1, targetLED_2, targetLED_3},
    {targetLED_1, targetLED_3, targetLED_2},
    {targetLED_2, targetLED_1, targetLED_3},
    {targetLED_2, targetLED_3, targetLED_1},
    {targetLED_3, targetLED_1, targetLED_2},
    {targetLED_3, targetLED_2, targetLED_1}
};

static struct TargetStatus target;      // active target and round score
static uint32_t ledOrderChoice;         // LED order for this game, row 0 to 5
static uint32_t previousSampleTime;     // previous hold sample time in us
static uint32_t previousSampleInRange;  // 1 if the previous sample matched the target

static void enterHoming(void);
static void resetGame(enum GameResult result);
static void resetCycle(void);
static void startCycle(uint32_t now);
static uint32_t checkBallAtTarget(uint32_t ballTarget);
static void accumulateHoldingTime(uint32_t ballTarget, uint32_t sampleTime);

// set the starting states and home the arm if needed
void initAllStateMachines(void)
{
    resetCycle();                                 // clear round and scoring history
    gameState = WELCOME;                          // wait for START
    roundState = ROUND_INACTIVE;                  // no active round
    resetPumpStateMachine();

    if(readClockStart() != MOTOR_SENSOR_BLOCKED)  // # IF the arm is away from START at power-up
    {
        enterHoming();                            // return the arm home before play
    }
}

// read the current game state
enum GameState readGameState(void)
{
    return gameState;
}


// handle one game event in WELCOME, SPOOLING, HOMING or PLAYING
void runGameStateMachine(struct Event event)
{
    switch(gameState)
    {
        case WELCOME:
            switch(event.type)
            {
                case START_BUTTON_PRESSED:
                    if(readClockStart() == MOTOR_SENSOR_BLOCKED && readClockEnd() != MOTOR_SENSOR_BLOCKED)  // # IF the arm blocks START and END is clear
                    {
                        clearEvent();                                                                       // discard events from WELCOME
                        resetPumpStateMachine();                                                            // require a new pump stroke
                        startSpoolUp();                                                                     // start the fan and countdown beeps
                        gameState = SPOOLING;                                                               // wait for fan speed and countdown
                    }
                    else if(readClockStart() != MOTOR_SENSOR_BLOCKED)                                       // # IF the arm is away from START
                    {
                        enterHoming();                                                                      // home the arm before another start attempt
                    }
                    break;

                case STOP_REQUESTED:
                    resetGame(STOPPED);
                    break;

                case QUEUE_OVERFLOW:
                    resetGame(EVENT_QUEUE_ERROR);
                    break;

                default:
                    break;
            }
            break;

        case SPOOLING:
            if(event.type == FAN_SPOOLED)                                                                   // # IF fan speed and countdown are ready
            {
                uint32_t now = readTimer2();                                                                // game start time in us
                ledOrderChoice = (now / 1000) % 6;                                                          // use timer milliseconds to pick one of 6 LED orders
                startGame(now);                                                                             // fill the tank and start the clock arm
                resetCycle();                                                                               // clear the score for this game
                startCycle(now);                                                                            // light the first target and start its timer
                gameState = PLAYING;                                                                        // accept play events
            }
            else if(event.type == FAN_SPOOL_FAILED || event.type == STOP_REQUESTED) resetGame(STOPPED);     // # IF startup failed or STOP was requested, end startup
            else if(event.type == QUEUE_OVERFLOW) resetGame(EVENT_QUEUE_ERROR);                             // # IF events were lost, record a queue error
            break;

        case HOMING:
            if((event.type == MOTOR_HOME_CHANGED && event.value) || event.type == MOTOR_FAULT)              // # IF the arm reached START or the motor reported a fault
            {
                stopClockArm();                                                                             // end the return move
                gameState = WELCOME;
                resetStartButton();                                                                         // require a release before another start
            }
            else if(event.type == STOP_REQUESTED) resetGame(STOPPED);                                       // # IF STOP was requested, record a stopped result
            else if(event.type == QUEUE_OVERFLOW) resetGame(EVENT_QUEUE_ERROR);                             // # IF events were lost, record a queue error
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
                    stopClockArm();                                                                         // stop the arm, round scoring continues
                    break;

                case MOTOR_END_CHANGED:
                    if(event.value) stopClockArm();                                                         // # IF the arm blocks END, stop the motor
                    break;

                case ROUND_PASSED:
                case ROUND_FAILED:
                    if(event.type == ROUND_PASSED) target.roundsPassed++;                                   // # IF the round passed, count one capture

                    if(target.roundNumber == TARGET_ROUND_COUNT)                                            // # IF this was the last round
                    {
                        resetGame(target.roundsPassed >= CAPTURES_TO_WIN ? WON : LOST);                     // win when the capture count meets the minimum
                    }
                    else
                    {
                        startCycle(target.holdingStartTime + TARGET_HOLD_US);                               // start the next round at the scheduled end of this hold
                    }
                    break;

                case PUMP_COMPLETE:
                    addAir();                                                                               // credit one complete lever stroke
                    break;

                case HAND_PRESENT:
                case HAND_CHANGED:
                    updateFan(event.value);                                                                 // set the ball height command from hand distance
                    break;

                case HAND_REMOVED:
                    updateFan(0);                                                                           // clear the hand command
                    break;

                default:
                    break;
            }
            break;

        default:
            resetGame(EVENT_QUEUE_ERROR);                                                                   // reset after an unknown game state
            break;
    }
}

// move the clock arm back to START
static void enterHoming(void)
{
    gameState = HOMING;  // watch for the START sensor or a motor fault
    startHoming();       // start the return move
}

// end play, save the result and return the arm home if needed
static void resetGame(enum GameResult result)
{
    clearEvent();                                                                  // discard events left from this game
    resetPumpStateMachine();
    roundState = ROUND_INACTIVE;                                                   // stop scoring ball samples
    stopRoundTimer();                                                              // cancel the reposition or hold timeout

    target.activeLED = targetLED_OFF;                                              // clear the selected target
    resetBallFilter();
    stopGame(result);                                                              // stop the outputs and save the result

    gameState = WELCOME;
    resetStartButton();                                                            // require a fresh button press

    if(!readGameStatus()->motorFault && readClockStart() != MOTOR_SENSOR_BLOCKED)  // # IF the arm is away from START and the motor has no fault
        enterHoming();                                                             // return the arm home
}


// time the reposition and hold periods and score one round
void runCycleStateMachine(struct Event event)
{
    if(gameState != PLAYING)                                                                  // # IF the game is outside PLAYING
    {
        return;                                                                               // skip round timing and scoring
    }

    switch(roundState)
    {
        case REPOSITIONING:
            if(event.type == REPOSITION_TIMEOUT)                                              // # IF the reposition period ended
            {
                target.holdingStartTime = target.repositionStartTime + TARGET_REPOSITION_US;  // start the hold at the scheduled reposition deadline
                target.timeInRange = 0;                                                       // start with zero time on target
                previousSampleTime = event.time;                                              // save the first sample time in us
                previousSampleInRange = checkBallAtTarget(event.value);                       // use this reading for the first hold interval

                startRoundTimer(HOLDING_TIMEOUT, target.holdingStartTime, TARGET_HOLD_US);    // schedule the hold deadline
                roundState = HOLDING;                                                         // start scoring ball samples
            }
            break;

        case HOLDING:
            if(event.type == BALL_SAMPLE_READY)                                               // # IF a new ball sample arrived
            {
                accumulateHoldingTime(event.value, event.time);                               // count the interval since the previous sample
            }
            else if(event.type == HOLDING_TIMEOUT)                                            // # IF the hold period ended
            {
                accumulateHoldingTime(event.value, event.time);                               // count the last interval up to the deadline
                roundState = ROUND_INACTIVE;                                                  // finish scoring this round

                if(target.timeInRange >= TARGET_REQUIRED_TIME_US)                             // # IF on-target time meets the hold requirement
                {
                    queEvent(ROUND_PASSED, 0);                                                // report a capture to the game
                }
                else
                {
                    queEvent(ROUND_FAILED, 0);                                                // report a missed target to the game
                }
            }
            break;

        case ROUND_INACTIVE:
        default:
            break;
    }
}


// select the next target LED and start its reposition timer
static void startCycle(uint32_t now)
{
    resetBallFilter();                                                 // discard samples from the previous round
    target.activeLED = ledOrders[ledOrderChoice][target.roundNumber];  // take the next LED from this game’s order
    showTarget(target.activeLED);                                      // light the LED and play its beep pattern

    target.distance = targetDistances[target.activeLED - 1];           // LED 1 uses index 0
    target.roundNumber = target.roundNumber + 1;                       // count the round just started

    target.repositionStartTime = now;                                  // scheduled round start in us
    target.timeInRange = 0;                                            // clear the previous hold time
    previousSampleInRange = 0;

    startRoundTimer(REPOSITION_TIMEOUT, now, TARGET_REPOSITION_US);    // schedule the end of repositioning
    roundState = REPOSITIONING;
}

// read the current round phase
enum RoundState readCycleState(void)
{
    return roundState;
}

// clear the score, target and sample history for a new game
static void resetCycle(void)
{
    target.roundNumber = 0;     // next round uses the first slot in the LED order
    target.roundsPassed = 0;    // start with zero captures
    target.activeLED = targetLED_OFF;
    target.distance = 0;

    target.repositionStartTime = 0;
    target.holdingStartTime = 0;
    target.timeInRange = 0;     // accumulated hold time in us

    previousSampleTime = 0;
    previousSampleInRange = 0;  // no previous sample on target
}

// check whether the ball is at the selected LED
static uint32_t checkBallAtTarget(uint32_t ballTarget)
{
    return target.activeLED != targetLED_OFF && ballTarget == (uint32_t)target.activeLED;  // 1 when the sample matches the active LED, 0 otherwise
}

// count time spent at the target during the hold period
static void accumulateHoldingTime(uint32_t ballTarget, uint32_t sampleTime)
{
    uint32_t previousElapsed;
    uint32_t currentElapsed;
    uint32_t sampleGap;

    previousElapsed = previousSampleTime - target.holdingStartTime;                  // previous sample time since hold start, in us
    currentElapsed = sampleTime - target.holdingStartTime;                           // current sample time since hold start, in us
    sampleGap = sampleTime - previousSampleTime;                                     // time between readings, in us

    if(currentElapsed > TARGET_HOLD_US)                                              // # IF the reading came after the hold deadline
    {
        currentElapsed = TARGET_HOLD_US;                                             // stop counting at the deadline
    }

    if(previousSampleInRange != 0 && sampleGap <= BALL_SAMPLE_MAX_GAP_US             // # IF the last sample was on target and the gap is short enough
       && previousElapsed < TARGET_HOLD_US && currentElapsed >= previousElapsed)     // only count forward time inside the hold period
    {
        target.timeInRange = target.timeInRange + currentElapsed - previousElapsed;  // add this interval to the score in us
    }

    previousSampleTime = sampleTime;                                                 // use this timestamp for the next interval
    previousSampleInRange = checkBallAtTarget(ballTarget);                           // use this ball position until the next sample
}



// read the selected target, round score and timing
const struct TargetStatus * readTargetCurrent(void)
{
    return &target;
}

// check for a completed pump stroke during play
void runPumpStateMachine(struct Event event)
{
    if(gameState == PLAYING && advancePumpStroke(&pumpState, event.type))  // # IF playing and the lever completed a full stroke
    {
        queEvent(PUMP_COMPLETE, 0);                                        // send one pump completion to the game
    }
}

// track minimum to maximum and back to minimum, return 1 for a full stroke
uint32_t advancePumpStroke(enum PumpState *state, enum EventType limit)
{
    switch(*state)
    {
        case PUMP_WAIT_FOR_MINIMUM:
            if(limit == LEVER_REACHED_MINIMUM) *state = PUMP_WAIT_FOR_MAXIMUM;  // # IF the lever is at minimum, wait for maximum
            break;

        case PUMP_WAIT_FOR_MAXIMUM:
            if(limit == LEVER_REACHED_MAXIMUM) *state = PUMP_WAIT_FOR_RETURN;   // # IF the lever is at maximum, wait for its return
            break;

        case PUMP_WAIT_FOR_RETURN:
            if(limit == LEVER_REACHED_MINIMUM)                                  // # IF the lever returned to minimum
            {
                *state = PUMP_WAIT_FOR_MAXIMUM;                                 // the next stroke starts from this minimum
                return 1;                                                       // one complete stroke
            }
            break;
    }
    return 0;                                                                   // stroke incomplete
}

// reset stroke tracking to wait for the lever minimum
void resetPumpStateMachine(void)
{
    pumpState = PUMP_WAIT_FOR_MINIMUM;  // require a minimum reading before counting a stroke
    resetLeverChecker();                // report the current lever endpoint on the next check
}
