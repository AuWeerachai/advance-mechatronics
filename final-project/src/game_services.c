// pull in all the hardware + game modules we lean on
#include "config_output.h"
#include "ball_height_control.h"
#include "config_sensor.h"
#include "game_services.h"
#include "game_stateMachine.h"
#include "game_config.h"
#include "game_framework.h"
#include "motor_position.h"
#include "fan_control.h"
#include "serial.h"
#include "sensors.h"
#include "led.h"
#include "sounds.h"
#include "stm32f446xx_timer_mort.h"

// the one shared game status struct everyone reads
static struct GameStatus game;
// how many times START got hit, just for the debug print
static uint32_t startPressCount;
// FAN_SPOOLING: game start, spinning up to FAN_SPOOL_RPM.
// FAN_HOLDING:  holding FAN_SPOOL_RPM (no hand detected, or waiting for the game to start).
// FAN_TRACKING: ball height control from the hand zone.
static enum { FAN_IDLE, FAN_SPOOLING, FAN_HOLDING, FAN_TRACKING, FAN_FAULT } fanState;
// timestamps for the tach and ball watchdogs
static uint32_t lastTach, lastValidBall, lastSafeBall;
// when spool-up began and how many good rpm reads in a row
static uint32_t spoolStartTime, spoolReadyCount;
static uint32_t atSpeed; // 1 once the fan has reached 4000 RPM during the countdown.
// last time we charged air usage
static uint32_t lastAirTime;
// air budget left, in pwm-duty x microseconds
static uint64_t airRemaining;
// when the round clock started
static uint32_t gameStartTime;

// how many air LEDs should be on, rounded up
static uint32_t airLEDCount(void)
{
    // Keep the last LED lit while there is any air in the tank.
    return (game.airLevel + AIR_PER_LED - 1) / AIR_PER_LED;
}

// kill the fan and reset the height PID
static void stopHeightControl(void)
{
    // fan target to 0, grab the resulting duty
    game.fanDuty = setFanTargetRPM(0);
    // mark fan as idle
    fanState = FAN_IDLE;
    // wipe PID state so next start is clean
    resetBallHeightControl();
}

// park the fan at spool speed while we wait for a hand
static void holdSpoolSpeed(void)
{
    // Keep the fan spinning at the start speed instead of stopping it.
    if(fanState != FAN_HOLDING)
    {
        // fresh PID for when tracking starts again
        resetBallHeightControl();
        // now we're holding
        fanState = FAN_HOLDING;
    }
    // ask for spool rpm, keep the duty for status
    game.fanDuty = setFanTargetRPM(FAN_SPOOL_RPM);
}

// pick fan behavior based on game state, air and hand
static void applyGameFan(void)
{
    // map hand to a ball height, only while playing
    game.requestedBallMm = game.result == IN_PROGRESS ? handToBallDistanceMm(game.handDistance) : 0;
    if(game.result != IN_PROGRESS || airRemaining == 0) stopHeightControl(); // Game over or out of air.
    else if(game.requestedBallMm == 0) holdSpoolSpeed();                    // No hand: hold 4000 RPM.
    // sync the duty we report with what the fan is doing
    game.fanDuty = readFanDuty();
}

// kick the fan to spool rpm and start the 3-2-1 countdown
void startSpoolUp(void)
{
    // clean PID before we start
    resetBallHeightControl();
    // we're spooling now
    fanState = FAN_SPOOLING;
    // note when spooling started for countdown/timeout
    spoolStartTime = readTimer2();
    // no good rpm reads yet
    spoolReadyCount = 0;
    // not at speed yet
    atSpeed = 0;
    // ask the fan for spool rpm
    game.fanDuty = setFanTargetRPM(FAN_SPOOL_RPM);
    startCountdownBeeps(); // Stops the welcome tune and beeps "3, 2, 1".
}

// Called for each tach reading while spooling.
// The game starts when BOTH are true:
//   - the "3, 2, 1" countdown is over (FAN_COUNTDOWN_US after START), and
//   - the fan has reached 4000 RPM (so the ball is already in the air).
static void checkSpoolUp(uint32_t rpm, uint32_t now)
{
    // still checking if the fan got up to speed
    if(atSpeed == 0)
    {
        // count in-range rpm reads, ignore junk tach values
        if(rpm >= FAN_SPOOL_READY_RPM && rpm <= FAN_TACH_MAX_VALID_RPM) spoolReadyCount++;
        // one bad read resets the streak
        else spoolReadyCount = 0;
        // enough good reads in a row, call it at speed
        if(spoolReadyCount >= FAN_SPOOL_READY_SAMPLES) atSpeed = 1;
    }

    // at speed and countdown done, let's go
    if(atSpeed != 0 && now - spoolStartTime >= FAN_COUNTDOWN_US)
    {
        fanState = FAN_HOLDING;   // Keep 4000 RPM until height control takes over.
        queEvent(FAN_SPOOLED, 0); // Game starts: air LEDs come on.
    }
    // never got up to speed in time, give up
    else if(atSpeed == 0 && now - spoolStartTime >= FAN_SPOOL_TIMEOUT_US)
    {
        // shut the fan down
        stopHeightControl();
        // tell the state machine spool-up failed
        queEvent(FAN_SPOOL_FAILED, 0);
    }
}

// run height control on each new ball reading
static void controlBallHeight(uint32_t mm, uint32_t now)
{
    // mm to cm, rounded
    game.ballDistance = (mm + 5) / 10;
    // nothing to do without a hand, air, or if the fan faulted
    if(!game.requestedBallMm || !airRemaining || fanState == FAN_FAULT) return;
    // not tracking yet, see if we can start
    if(fanState == FAN_IDLE || fanState == FAN_HOLDING)
    {
        // ball too close to the top, wait for it to drop into range
        if(mm < BALL_TOP_COMMAND_MM) return;
        // Start height control right away; the height PID picks the first fan speed.
        lastTach = lastValidBall = lastSafeBall = now;
        // switch to tracking mode
        fanState = FAN_TRACKING;
    }
    // any reading at all counts as a valid ball
    if(mm) lastValidBall = now;
    // ball below the top limit counts as safe
    if(mm >= BALL_TOP_COMMAND_MM) lastSafeBall = now;
    // lost the ball 300 ms or stuck near the top 40 ms, bail
    if(now - lastValidBall >= 300000U || (mm && now - lastSafeBall >= 40000U && mm < BALL_TOP_COMMAND_MM))
    {
        // stop the fan, height control is off
        stopHeightControl();
        // done here
        return;
    }
    // got rpm, so the tach is alive
    if(game.fanRPM) lastTach = now;
    // only steer the fan while tracking
    if(fanState == FAN_TRACKING)
    {
        // no tach for 4 s, something is wrong
        if(now - lastTach >= 4000000U)
        {
            // stop the fan
            stopHeightControl();
            // and flag a fault so we don't restart
            fanState = FAN_FAULT;
        }
        // ball in usable range, run the height PID
        else if(mm >= BALL_TOP_COMMAND_MM)
        {
            // PID gives an rpm; also tell it if pwm is already maxed
            uint32_t rpm = requestHeightRPM(game.requestedBallMm, mm, game.fanRPM, now,
                                            readFanDuty() >= FAN_DUTY_SCALE);
            // push the new rpm target to the fan
            game.fanDuty = setFanTargetRPM(rpm);
        }
        // ball above the top limit, can't trust it
        else
        {
            // tell the PID we skipped one, fan keeps running
            skipBallHeightSample(now);
        }
    }
}

// read-only access to game status for other modules
const struct GameStatus * readGameStatus(void)
{
    // hand back a pointer to our struct
    return &game;
}

// reset everything to power-on state
void initServices(void)
{
    // zero the start press counter
    startPressCount = 0;
    // clear all the game status fields
    game.handDistance = 0;
    game.ballDistance = 0;
    game.requestedBallMm = 0;
    game.pumpCount = 0;
    airRemaining = 0;
    game.airLevel = 0;
    game.elapsedSeconds = 0;
    game.fanDuty = 0;
    game.motorAtHome = 0;
    game.motorAtEnd = 1; // Wait for the first motor sensor event before accepting start.
    // no queue errors, rpm or motor fault yet
    game.queueErrors = 0;
    game.fanRPM = 0;
    game.motorFault = 0;
    // game hasn't started
    game.result = NOT_STARTED;
    // set up the fan pwm/control
    initFanControl();
    // make sure the fan is off
    stopHeightControl();
    // clock arm motor off
    stopClockArm();
    // all air LEDs off
    writeAirLEDs(0);
    // no target LED lit
    showTarget(0);
    startWelcomeTune(); // WELCOME phase sound.
}

// light one target LED (0 = none) and beep its number
void showTarget(uint32_t number)
{
    // During play, illuminate the selected target regardless of the ball position.
    writeTargetLED(1, number == 1);
    writeTargetLED(2, number == 2);
    writeTargetLED(3, number == 3);
    // only beep if a target is actually picked
    if(number != 0)
    {
        startTargetBeeps(number); // Beep the LED number, then play the ball-height tone.
    }
}

// send the clock arm back home
void startHoming(void)
{
    // grab fresh sensor readings first
    refreshSensors();
    // clear any old motor fault
    game.motorFault = 0;
    // start the homing move
    homeClockArm(readTimer2());
}

// set up a fresh game once the fan is spooled
void startGame(uint32_t now)
{
    // grab a steady hand reading to start from
    game.handDistance = readQualifiedHandDistance();
    // no pumps yet
    game.pumpCount = 0;
    // starting air percentage
    game.airLevel = AIR_AT_START;
    // air budget matching that percentage
    airRemaining = AIR_AT_START * AIR_BUDGET_PER_PERCENT;
    // remember when the game started
    gameStartTime = now;
    // air usage starts counting now
    lastAirTime = gameStartTime;
    // show starting air on the LEDs
    writeAirLEDs(airLEDCount());
    // clear any old motor fault
    game.motorFault = 0;
    // start the clock arm sweep
    startClockArm(now);
    // timer starts at 0
    game.elapsedSeconds = 0;
    // game is live
    game.result = IN_PROGRESS;
    resetBallHeightControl(); // Fan keeps spinning at 4000 RPM; height control starts from there.
    // grab an initial ball height in cm
    game.ballDistance = calculateBallDistanceMm(readBallSensor()) / 10;
    // refresh the sensors
    refreshSensors();
    // let the fan logic pick up from here
    applyGameFan();
}

// end the game and clean up
void stopGame(enum GameResult result)
{
    // refresh sensors one last time
    refreshSensors();
    // clear pumps and air
    game.pumpCount = 0;
    airRemaining = 0;
    game.airLevel = 0;
    // save how it ended
    game.result = result;
    // game's not in progress anymore so this stops the fan
    applyGameFan();
    // park the clock arm
    stopClockArm();
    // air LEDs off
    writeAirLEDs(0);
    // target LEDs off
    showTarget(0);
    // End-of-game sound: win or lose tune (each then returns to the welcome tune).
    if(result == WON) startWinTune();
    // lost, play the lose tune
    else if(result == LOST) startLoseTune();
    else startWelcomeTune(); // Stopped or error: straight back to the welcome tune.
}

// one lever pump; enough of them buys more air
void addAir(void)
{
    // count this pump
    game.pumpCount = game.pumpCount + 1;
    // enough pumps for another LED's worth
    if(game.pumpCount >= PUMPS_PER_AIR_LED)
    {
        // reset pump count
        game.pumpCount = 0;
        // add air budget
        airRemaining += AIR_PER_LED * AIR_BUDGET_PER_PERCENT;
        // cap at a full tank
        if(airRemaining > AIR_FULL_BUDGET) airRemaining = AIR_FULL_BUDGET;
        // bump the displayed air percent too
        game.airLevel = game.airLevel + AIR_PER_LED;
        // don't go over max
        if(game.airLevel > AIR_MAXIMUM)
        {
            // clamp it
            game.airLevel = AIR_MAXIMUM;
        }
        // update the air LEDs
        writeAirLEDs(airLEDCount());
        // recheck the fan, might restart if we had run out
        applyGameFan();
    }
}

// new hand reading, update the fan
void updateFan(uint32_t handDistance)
{
    // store the hand distance
    game.handDistance = handDistance;
    // re-run fan logic
    applyGameFan();
}

// burn air based on fan duty and update the clock
static void updateAir(uint32_t now)
{
    // Charge the PWM that was actually applied during the preceding interval.
    uint64_t used = (uint64_t)readFanDuty() * (now - lastAirTime);
    // move the air timestamp forward
    lastAirTime = now;
    // elapsed whole seconds
    game.elapsedSeconds = (now - gameStartTime) / 1000000U;
    // nothing used or already empty, done
    if(used == 0 || airRemaining == 0) return;

    // remember LED count so we only redraw on change
    uint32_t previousLEDs = airLEDCount();
    // used up everything that was left
    if(used >= airRemaining)
    {
        // tank empty
        airRemaining = 0;
        game.airLevel = 0;
        // out of air, stop the fan
        stopHeightControl();
    }
    // still some air left
    else
    {
        // subtract what we used
        airRemaining -= used;
        // drop air percent until it matches what's left
        while(airRemaining <= (game.airLevel - 1U) * AIR_BUDGET_PER_PERCENT)
            // one percent down
            game.airLevel--;
    }
    // redraw LEDs only if the count changed
    if(airLEDCount() != previousLEDs) writeAirLEDs(airLEDCount());
}

// print the how-to-play text over serial
void printGameInstruction(void)
{
    // serial still busy, skip this one
    if(beginSerialMessage() == 0)
    {
        // try again later
        return;
    }
    // title and controls
    writeSerialText("Air Levitation Tower\r\n");
    writeSerialText("Press the external button at HOME to play, or away from HOME to return. Serial: p=pump, t=stop clock arm, x=stop, ?=help\r\n");
    // how many pumps per air LED
    writeSerialText("Full strokes per +");
    writeSerialNumber(AIR_PER_LED);
    writeSerialText("% air: ");
    writeSerialNumber(PUMPS_PER_AIR_LED);
    // number of rounds and restart hint
    writeSerialText(". Rounds: ");
    writeSerialNumber(TARGET_ROUND_COUNT);
    writeSerialText(". Release and press START for a new game.\r\n");
}

// print the game result as text
static void printGameResult(void)
{
    // pick the word for the current result
    switch(game.result)
    {
        // won/lost/stopped/queue error each get their label
        case WON:
            writeSerialText("WON");
            break;
        case LOST:
            writeSerialText("LOST");
            break;
        case STOPPED:
            writeSerialText("STOPPED");
            break;
        case EVENT_QUEUE_ERROR:
            writeSerialText("QUEUE ERROR");
            break;
        // anything else means we're at welcome
        default:
            writeSerialText("WELCOME");
            break;
    }
}

// print mm as cm with one decimal
static void printDistanceCm(uint32_t distanceMm)
{
    // whole cm
    writeSerialNumber(distanceMm / 10);
    // decimal point and tenths
    writeSerialText(".");
    writeSerialNumber(distanceMm % 10);
    // unit
    writeSerialText(" cm");
}

// big one-line status dump over serial
void printGameStatus(void)
{
    // current round info
    const struct TargetStatus * target;

    // skip if serial is still busy
    if(beginSerialMessage() == 0)
    {
        return; // Keep servicing the game if a previous message is still pending.
    }
    // grab the current round/target
    target = readTargetCurrent();
    // mid-game: print round and ball info
    if(readGameState() == PLAYING)
    {
        // round x/total
        writeSerialText("Round: ");
        writeSerialNumber(target->roundNumber);
        writeSerialText("/");
        writeSerialNumber(TARGET_ROUND_COUNT);
        // say whether we're repositioning or holding
        if(readCycleState() == REPOSITIONING)
        {
            // ball moving to the new target
            writeSerialText(" REPOSITION");
        }
        else
        {
            // ball should be sitting on target
            writeSerialText(" HOLD");
        }
        // which target LED and its height
        writeSerialText(" | targetLED_");
        writeSerialNumber(target->activeLED);
        writeSerialText(": ");
        writeSerialNumber(target->distance);
        writeSerialText(" cm | Ball: ");
        // no ball reading
        if(game.ballDistance == 0)
        {
            writeSerialText("out of range");
        }
        else
        {
            // ball height in cm
            writeSerialNumber(game.ballDistance);
            writeSerialText(" cm");
        }
        // time in range vs required, in ms
        writeSerialText(" | In range: ");
        writeSerialNumber(target->timeInRange / 1000);
        writeSerialText("/");
        writeSerialNumber(TARGET_REQUIRED_TIME_US / 1000);
        writeSerialText(" ms");
    }
    // not playing: show result and ball height
    else
    {
        // result label
        printGameResult();
        // ball label
        writeSerialText(" | Ball: ");
        // filtered ball distance in mm
        uint32_t ballMm = calculateBallDistanceMm(readFilteredBallSensor());
        // print it if we got a reading
        if(ballMm) printDistanceCm(ballMm);
        // else say no ball
        else writeSerialText("out of range");
        // add what phase we're in
        if(readGameState() == SPOOLING)
            writeSerialText(" | SPOOLING fan to 4000 RPM");
        // homing the clock arm
        else if(readGameState() == HOMING)
            writeSerialText(" | HOMING");
        // otherwise show the start button state
        else if(readStartButton())
            writeSerialText(" | PF15=0 (pressed)");
        // not pressed
        else
            writeSerialText(" | PF15=1 (released)");
        // remind them to press start to home the arm
        if(readGameState() == WELCOME && !game.motorAtHome) writeSerialText(" | Press START to home");
    }
    // show captures once a game has run
    if(game.result == IN_PROGRESS || game.result == WON || game.result == LOST)
    {
        // rounds passed / total
        writeSerialText(" | Captures: ");
        writeSerialNumber(target->roundsPassed);
        writeSerialText("/");
        writeSerialNumber(TARGET_ROUND_COUNT);
    }
    // flag a clock arm fault
    if(game.motorFault) writeSerialText(" | Clock arm fault");
    // start press count
    writeSerialText(" | START presses=");
    writeSerialNumber(startPressCount);
    // hand distance label
    writeSerialText(" | Hand: ");
    // no hand seen
    if(game.handDistance == 0)
    {
        writeSerialText("out of range");
    }
    else
    {
        // hand distance in cm
        writeSerialNumber(game.handDistance);
        writeSerialText(" cm");
    }
    // while playing, show what we're asking the ball and fan to do
    if(readGameState() == PLAYING)
    {
        // ball height request
        writeSerialText(" | Ball request: ");
        // print it, or off if no hand
        if(game.requestedBallMm) printDistanceCm(game.requestedBallMm);
        else writeSerialText("off");
        // fan rpm target
        writeSerialText(" | Fan request: ");
        writeSerialNumber(readFanTargetRPM());
        writeSerialText(" RPM");
        // note if the tach timed out
        if(fanState == FAN_FAULT) writeSerialText(" (tach timeout)");
    }
// extra raw sensor dump when debugging
#if PRINT_SENSOR_DEBUG
    // raw adc values
    writeSerialText(" | ADC hand=");
    writeSerialNumber(readHandSensor());
    writeSerialText(" ball=");
    writeSerialNumber(readBallSensor());
    writeSerialText(" filtered=");
    writeSerialNumber(readFilteredBallSensor());
    writeSerialText(" lever=");
    writeSerialNumber(readLeverSensor());
    // clock arm limit switches
    writeSerialText(" | Clock START=");
    writeSerialNumber(game.motorAtHome);
    writeSerialText(" END=");
    writeSerialNumber(game.motorAtEnd);
#endif
    // pump progress
    writeSerialText(" | Pump: ");
    writeSerialNumber(game.pumpCount);
    writeSerialText("/");
    writeSerialNumber(PUMPS_PER_AIR_LED);
    // elapsed time
    writeSerialText(" | Time: ");
    writeSerialNumber(game.elapsedSeconds);
    // air percent
    writeSerialText(" s | Air: ");
    writeSerialNumber(game.airLevel);
    // air LEDs lit / total
    writeSerialText("% | LEDs: ");
    writeSerialNumber(airLEDCount());
    writeSerialText("/");
    writeSerialNumber(AIR_LED_COUNT);
    // fan pwm as a percent
    writeSerialText(" | PWM: ");
    writeSerialNumber(game.fanDuty / 10);
    // rpm label
    writeSerialText("% | RPM: ");
    // only print rpm if the tach is wired
    if(FAN_TACH_CONNECTED != 0)
    {
        // actual rpm
        writeSerialNumber(game.fanRPM);
    }
    else
    {
        // no tach hooked up
        writeSerialText("not connected");
    }
    // end of line
    writeSerialText("\r\n");
}


// main event dispatcher, routes each event to its handler
void executeService(struct Event event)
{
    // charge air usage first if a game is running
    if(game.result == IN_PROGRESS) updateAir(readTimer2());
    // route by event type
    switch(event.type)
    {
        // lever hit an end, feed the pump state machine
        case LEVER_REACHED_MINIMUM:
        case LEVER_REACHED_MAXIMUM:
            // handle the pump stroke
            runPumpStateMachine(event);
            break;

        // hand events: store distance, pass to game logic
        case HAND_PRESENT:
        case HAND_CHANGED:
        case HAND_REMOVED:
            // save the new hand distance
            game.handDistance = event.value;
            // let the game state machine react
            runGameStateMachine(event);
            break;

        // ball sample and round timers go to the cycle machine
        case BALL_SAMPLE_READY:
        case REPOSITION_TIMEOUT:
        case HOLDING_TIMEOUT:
            // run the round logic
            runCycleStateMachine(event);
            break;

        // new ball height for the height PID
        case BALL_HEIGHT_READY:
            // only use it if it's fresh (within two samples)
            if(readTimer2() - event.time <= 2U * HEIGHT_SAMPLE_US)
                // run height control
                controlBallHeight(event.value, event.time);
            else
                skipBallHeightSample(readTimer2()); // Too old to use: skip it, keep the fan running.
            break;

        // new tach reading
        case FAN_RPM_READY:
            // store it
            game.fanRPM = event.value;
            // fan is supposed to be running, so run the rpm loop
            if(fanState == FAN_SPOOLING || fanState == FAN_HOLDING || fanState == FAN_TRACKING)
                // update fan duty from the measured rpm
                game.fanDuty = updateFanRPM(game.fanRPM);
            // still spooling? check if we're ready
            if(fanState == FAN_SPOOLING)
                // see if the game can start
                checkSpoolUp(game.fanRPM, event.time);
            break;

        // spool result goes to the game state machine
        case FAN_SPOOLED:
        case FAN_SPOOL_FAILED:
            // pass it along
            runGameStateMachine(event);
            break;

        // periodic motor update
        case MOTOR_CONTROL_TICK:
            // if the arm stalls outside welcome, flag a fault
            if(readGameState() != WELCOME && !updateClockArm(readTimer2()))
                // queue the fault event
                queEvent(MOTOR_FAULT, 0);
            break;
        // clock arm failed
        case MOTOR_FAULT:
            // remember the fault
            game.motorFault = 1;
            // let the game handle it
            runGameStateMachine(event);
            break;
        // home switch changed
        case MOTOR_HOME_CHANGED:
            // store home switch state
            game.motorAtHome = event.value;
            // let the game handle it
            runGameStateMachine(event);
            break;

        // end switch changed
        case MOTOR_END_CHANGED:
            // store end switch state
            game.motorAtEnd = event.value;
            // let the game handle it
            runGameStateMachine(event);
            break;

        // start pressed
        case START_BUTTON_PRESSED:
            // count it
            startPressCount++;
            // let the game handle it
            runGameStateMachine(event);
            break;
        // round/pump/timeout/stop events all go to game logic
        case ROUND_PASSED:
        case ROUND_FAILED:
        case PUMP_COMPLETE:
        case GAME_TIMEOUT:
        case STOP_REQUESTED:
            // pass it along
            runGameStateMachine(event);
            break;

        // time to print status
        case STATUS_TIMEOUT:
            // dump it
            printGameStatus();
            break;

        // user asked for help
        case HELP_REQUESTED:
            // print help
            printGameInstruction();
            break;

        // event queue overflowed
        case QUEUE_OVERFLOW:
            // count the error
            game.queueErrors = game.queueErrors + 1;
            // let the game handle it
            runGameStateMachine(event);
            break;

        // nothing to do
        case NO_EVENT:
        default:
            break;
    }
}
