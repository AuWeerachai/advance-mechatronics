// headers for state machine, services, sensors, motor and config
#include "game_stateMachine.h"
#include "game_framework.h"
#include "game_services.h"
#include "config_sensor.h"
#include "config_output.h"
#include "sensors.h"
#include "motor_position.h"
#include "stm32f446xx_timer_mort.h"
#include "game_config.h"

// top-level game state (welcome/spooling/playing/homing)
static enum GameState gameState;
// where we are in the lever pump stroke
static enum PumpState pumpState;
// where we are in the current target round
static enum RoundState roundState;

// target heights in cm, indexed by led number - 1
static const uint32_t targetDistances[TARGET_LED_COUNT] =
{
    // cm for led 1, 2, 3
    TARGET_LED_1_DISTANCE_CM,
    TARGET_LED_2_DISTANCE_CM,
    TARGET_LED_3_DISTANCE_CM
};

// current round info, also read for status prints
static struct TargetStatus target;
static uint32_t ledOrderChoice; // Row of ledOrders (random LED order) used this game, 0-5.
// timestamp of the last ball sample while holding
static uint32_t previousSampleTime;
// was the ball on target at the last sample
static uint32_t previousSampleInRange;


// local helpers, defined further down
static void resetCycle(void);
static void startCycle(uint32_t now);
static void enterHoming(void);
static uint32_t checkBallAtTarget(uint32_t ballTarget);
static void accumulateHoldingTime(uint32_t ballTarget, uint32_t sampleTime);

// put pump tracking back to waiting for lever at bottom
void resetPumpStateMachine(void)
{
    // lever has to hit bottom before a stroke counts
    pumpState = PUMP_WAIT_FOR_MINIMUM;
    // clear the lever limit checker too
    resetLeverChecker();
}

// set all state machines up at boot
void initAllStateMachines(void)
{
    // clear round/target info
    resetCycle();
    // start on the welcome screen
    gameState = WELCOME;
    // no round running
    roundState = ROUND_INACTIVE;
    // pump tracking back to start
    resetPumpStateMachine();
    // Power-up: send the clock arm home right away, so the first START press starts a game.
    if(readClockStart() != MOTOR_SENSOR_BLOCKED)
    {
        // arm isn't home, go home
        enterHoming();
    }
}

// getter for the game state
enum GameState readGameState(void)
{
    // current game state
    return gameState;
}
// getter for the round state
enum RoundState readCycleState(void)
{
    // current round state
    return roundState;
}

// switch to homing and start moving the arm back
static void enterHoming(void)
{
    // mark that we're homing
    gameState = HOMING;
    // kick off the motor toward home
    startHoming();
}

// end the game and clean everything up
static void resetGame(enum GameResult result)
{
    // drop any leftover events
    clearEvent();
    // reset pump stroke tracking
    resetPumpStateMachine();
    // no round running anymore
    roundState = ROUND_INACTIVE;
    // kill the round timer
    stopRoundTimer();
    // target led off
    target.activeLED = targetLED_OFF;
    // reset the ball height filter
    resetBallFilter();
    // stop arm, leds off, play win/lose tune
    stopGame(result);
    // back to welcome
    gameState = WELCOME;
    // need a fresh START press
    resetStartButton();
    // After any game end (win, lose, stop or error), send the arm home automatically,
    // unless the motor reported a fault.
    if(!readGameStatus()->motorFault && readClockStart() != MOTOR_SENSOR_BLOCKED)
        // send the arm home
        enterHoming();
}

// main game state machine, handles one event
void runGameStateMachine(struct Event event)
{
    // act based on which state we're in
    switch(gameState)
    {
        // waiting for START
        case WELCOME:
            // check what came in
            switch(event.type)
            {
                // player hit START
                case START_BUTTON_PRESSED:
                    // only start if arm is home and not at the end stop
                    if(readClockStart() == MOTOR_SENSOR_BLOCKED && readClockEnd() != MOTOR_SENSOR_BLOCKED)
                    {
                        // Spin the fan up first; the game starts when it reaches speed.
                        clearEvent();
                        // fresh pump tracking for the new game
                        resetPumpStateMachine();
                        // spin the fan up and do the 3-2-1 beeps
                        startSpoolUp();
                        // wait for fan to hit speed
                        gameState = SPOOLING;
                    }
                    // arm isn't home, can't start yet
                    else if(readClockStart() != MOTOR_SENSOR_BLOCKED)
                    {
                        // send it home first
                        enterHoming();
                    }
                    break;
                // stop asked for
                case STOP_REQUESTED:
                    // end and reset
                    resetGame(STOPPED);
                    break;
                // event queue overflowed
                case QUEUE_OVERFLOW:
                    // bail with a queue error
                    resetGame(EVENT_QUEUE_ERROR);
                    break;
                // anything else
                default:
                    break; // Ignore play events while waiting for a button press.
            }
            break;

        // fan spinning up, waiting for it to reach speed
        case SPOOLING:
            // fan's at speed
            if(event.type == FAN_SPOOLED)
            {
                // Fan is at speed and the ball is bobbing: start the game now
                // (air LEDs on, round timers, air drain and clock arm).
                uint32_t now = readTimer2();
                // Random LED order: the time in ms is unpredictable (START press and
                // fan spool time vary), so its remainder after dividing by 6 picks a row.
                ledOrderChoice = (now / 1000) % 6;
                // start game: air leds, timers, clock arm
                startGame(now);
                // clear round info
                resetCycle();
                // light the first target
                startCycle(now);
                // we're live
                gameState = PLAYING;
            }
            // fan never got there or stop asked, end it
            else if(event.type == FAN_SPOOL_FAILED || event.type == STOP_REQUESTED) resetGame(STOPPED);
            // queue overflow, end with error
            else if(event.type == QUEUE_OVERFLOW) resetGame(EVENT_QUEUE_ERROR);
            break;

        // arm moving back home
        case HOMING:
            // arm hit home (or motor faulted)
            if((event.type == MOTOR_HOME_CHANGED && event.value) || event.type == MOTOR_FAULT)
            {
                // stop the motor
                stopClockArm();
                // back to welcome
                gameState = WELCOME;
                // wait for a fresh START
                resetStartButton();
            }
            // stop asked, end it
            else if(event.type == STOP_REQUESTED) resetGame(STOPPED);
            // queue overflow, end with error
            else if(event.type == QUEUE_OVERFLOW) resetGame(EVENT_QUEUE_ERROR);
            break;

        // game running
        case PLAYING:
            // check what came in
            switch(event.type)
            {
                // stop asked
                case STOP_REQUESTED:
                    // end the game
                    resetGame(STOPPED);
                    break;
                // queue overflow
                case QUEUE_OVERFLOW:
                    // end with error
                    resetGame(EVENT_QUEUE_ERROR);
                    break;
                // motor fault or game time's up
                case MOTOR_FAULT:
                case GAME_TIMEOUT:
                    // stop the clock arm
                    stopClockArm();
                    break;
                // arm reached the end stop
                case MOTOR_END_CHANGED:
                    // stop it there
                    if(event.value) stopClockArm();
                    break;
                // round finished, pass or fail
                case ROUND_PASSED:
                case ROUND_FAILED:
                    // count it if they passed
                    if(event.type == ROUND_PASSED) target.roundsPassed++;
                    // was that the last round?
                    if(target.roundNumber == TARGET_ROUND_COUNT)
                    {
                        // win if enough rounds passed, else lose
                        resetGame(target.roundsPassed >= CAPTURES_TO_WIN ? WON : LOST);
                    }
                    else
                    {
                        // next round starts right when this hold window ends
                        startCycle(target.holdingStartTime + TARGET_HOLD_US);
                    }
                    break;
                // player finished a pump stroke
                case PUMP_COMPLETE:
                    // count it, adds air every few pumps
                    addAir();
                    break;
                // hand seen or moved
                case HAND_PRESENT:
                case HAND_CHANGED:
                    // set fan speed from hand distance
                    updateFan(event.value);
                    break;
                // hand gone
                case HAND_REMOVED:
                    // tell the fan logic there's no hand
                    updateFan(0);
                    break;
                // everything else
                default:
                    break; // Other events belong to their services or the cycle machine.
            }
            break;
        // unknown state, shouldn't happen
        default:
            // reset with an error
            resetGame(EVENT_QUEUE_ERROR);
            break;
    }
}

// round state machine: reposition then hold
void runCycleStateMachine(struct Event event)
{
    // only run during a game
    if(gameState != PLAYING)
    {
        // not playing, ignore
        return;
    }
    // act on the round phase
    switch(roundState)
    {
        // player moving ball to the new target
        case REPOSITIONING:
            // Entering the range early does not shorten the reposition period.
            if(event.type == REPOSITION_TIMEOUT)
            {
                // hold window starts exactly when reposition time ends
                target.holdingStartTime = target.repositionStartTime + TARGET_REPOSITION_US;
                // no hold time counted yet
                target.timeInRange = 0;
                // remember this sample time
                previousSampleTime = event.time;
                // is the ball on target right now
                previousSampleInRange = checkBallAtTarget(event.value);
                // start the hold timer
                startRoundTimer(HOLDING_TIMEOUT, target.holdingStartTime, TARGET_HOLD_US);
                // now holding
                roundState = HOLDING;
            }
            break;
        // counting time on target
        case HOLDING:
            // new ball reading
            if(event.type == BALL_SAMPLE_READY)
            {
                // add time if ball was on target
                accumulateHoldingTime(event.value, event.time);
            }
            // hold window over
            else if(event.type == HOLDING_TIMEOUT)
            {
                // count the last bit
                accumulateHoldingTime(event.value, event.time);
                // round done
                roundState = ROUND_INACTIVE;
                // enough time on target?
                if(target.timeInRange >= TARGET_REQUIRED_TIME_US)
                {
                    // pass
                    queEvent(ROUND_PASSED, 0);
                }
                else
                {
                    // fail
                    queEvent(ROUND_FAILED, 0);
                }
            }
            break;
        // no round running
        case ROUND_INACTIVE:
        default:
            break; // Await the game machine's next-cycle or end-game action.
    }
}

// Return 1 once, when the lever completes minimum -> maximum -> minimum.
uint32_t advancePumpStroke(enum PumpState *state, enum EventType limit)
{
    // step through the stroke
    switch(*state)
    {
        // lever needs to hit bottom first
        case PUMP_WAIT_FOR_MINIMUM:
            // then wait for top
            if(limit == LEVER_REACHED_MINIMUM) *state = PUMP_WAIT_FOR_MAXIMUM;
            break;
        // waiting for lever at top
        case PUMP_WAIT_FOR_MAXIMUM:
            // then wait for it to come back down
            if(limit == LEVER_REACHED_MAXIMUM) *state = PUMP_WAIT_FOR_RETURN;
            break;
        // waiting for lever back at bottom
        case PUMP_WAIT_FOR_RETURN:
            // back at bottom, stroke done
            if(limit == LEVER_REACHED_MINIMUM)
            {
                // next stroke just needs the top again
                *state = PUMP_WAIT_FOR_MAXIMUM;
                // one full pump
                return 1;
            }
            break;
    }
    // no full stroke yet
    return 0;
}

// feed lever events to the pump tracker
void runPumpStateMachine(struct Event event)
{
    // only count pumps during a game
    if(gameState == PLAYING && advancePumpStroke(&pumpState, event.type))
    {
        // tell the game a pump finished
        queEvent(PUMP_COMPLETE, 0);
    }
}

// Target selection, filtered ADC-band checks and holding-time calculations.
static void resetCycle(void)
{
    // clear target info and the sample history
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

// read-only pointer to current target info
const struct TargetStatus * readTargetCurrent(void)
{
    // hand back the target struct
    return &target;
}

// All 6 possible orders of the 3 target LEDs. One is picked at random for each game.
static const enum TargetLED ledOrders[6][3] = {
    // each row is one led order
    {targetLED_1, targetLED_2, targetLED_3},
    {targetLED_1, targetLED_3, targetLED_2},
    {targetLED_2, targetLED_1, targetLED_3},
    {targetLED_2, targetLED_3, targetLED_1},
    {targetLED_3, targetLED_1, targetLED_2},
    {targetLED_3, targetLED_2, targetLED_1}
};
// start a new round with the next target
static void startCycle(uint32_t now)
{
    // fresh filter so old readings don't count
    resetBallFilter();
    // pick this round's led from the random order
    target.activeLED = ledOrders[ledOrderChoice][target.roundNumber];
    // light it up
    showTarget(target.activeLED);
    // look up its height in cm
    target.distance = targetDistances[target.activeLED - 1];
    // bump round count
    target.roundNumber = target.roundNumber + 1;
    // reposition window starts now
    target.repositionStartTime = now;
    // no hold time yet
    target.timeInRange = 0;
    // ball not on target yet
    previousSampleInRange = 0;
    // time the reposition window
    startRoundTimer(REPOSITION_TIMEOUT, now, TARGET_REPOSITION_US);
    // player is repositioning
    roundState = REPOSITIONING;
}

// 1 if ball is in the active target's band
static uint32_t checkBallAtTarget(uint32_t ballTarget)
{
    // Only the selected target's confirmed ADC band counts.
    return target.activeLED != targetLED_OFF && ballTarget == (uint32_t)target.activeLED;
}

// add on-target time between the last sample and this one
static void accumulateHoldingTime(uint32_t ballTarget, uint32_t sampleTime)
{
    // time into the hold for prev/current sample, and the gap
    uint32_t previousElapsed;
    uint32_t currentElapsed;
    uint32_t sampleGap;

    // prev sample time into the hold window
    previousElapsed = previousSampleTime - target.holdingStartTime;
    // this sample time into the hold window
    currentElapsed = sampleTime - target.holdingStartTime;
    // time between the two samples
    sampleGap = sampleTime - previousSampleTime;
    // don't count past the end of the hold
    if(currentElapsed > TARGET_HOLD_US)
    {
        // clamp to the hold length
        currentElapsed = TARGET_HOLD_US;
    }

    // The previous sample describes the interval until this sample.
    // Do not award unobserved time if sampling was delayed or stopped.
    if(previousSampleInRange != 0 && sampleGap <= BALL_SAMPLE_MAX_GAP_US
       && previousElapsed < TARGET_HOLD_US && currentElapsed >= previousElapsed)
    {
        // add the time since the last sample
        target.timeInRange = target.timeInRange + currentElapsed - previousElapsed;
    }
    // this sample becomes the previous one
    previousSampleTime = sampleTime;
    // remember if the ball is on target now
    previousSampleInRange = checkBallAtTarget(ballTarget);
}
