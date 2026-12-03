#include "config_output.h"
#include "ball_height_control.h"
#include "config_sensor.h"
#include "game_services.h"
#include "game_stateMachine.h"
#include "game_config.h"
#include "game_framework.h"
#include "clock_control.h"
#include "fan_control.h"
#include "serial.h"
#include "sensors.h"
#include "led.h"
#include "sounds.h"
#include "stm32f446xx_timer_mort.h"

static struct GameStatus game;                          // game readings, outputs and result
static uint32_t startPressCount;                        // start presses shown in serial status

static enum { FAN_IDLE, FAN_SPOOLING, FAN_HOLDING, FAN_TRACKING, FAN_FAULT } fanState;
static uint32_t lastTach, lastValidBall, lastSafeBall;  // last times for nonzero RPM, valid distance and distance below the top limit, in us
static uint32_t spoolStartTime, spoolReadyCount;        // countdown start in us and consecutive good RPM readings
static uint32_t atSpeed;                                // 1 once the ready-speed check passes

static uint32_t lastAirTime;                            // last air-use update in us
static uint64_t airRemaining;                           // air left in PWM duty units × us
static uint32_t gameStartTime;                          // start of play in us

static void updateAir(uint32_t now);
static uint32_t airLEDCount(void);
static void applyGameFan(void);
static void controlBallHeight(uint32_t mm, uint32_t now);
static void checkSpoolUp(uint32_t rpm, uint32_t now);
static void holdSpoolSpeed(void);
static void stopHeightControl(void);
static void printGameResult(void);
static void printDistanceCm(uint32_t distanceMm);

// reset game status and set the outputs for WELCOME
void initServices(void)
{
    startPressCount = 0;
    game.handDistance = 0;
    game.ballDistance = 0;
    game.requestedBallMm = 0;  // 0 means no height command
    game.pumpCount = 0;

    airRemaining = 0;
    game.airLevel = 0;
    game.elapsedSeconds = 0;
    game.fanDuty = 0;

    game.motorAtHome = 0;
    game.fanRPM = 0;
    game.motorFault = 0;
    game.result = NOT_STARTED;

    initFanControl();
    stopHeightControl();       // fan off, height controller reset
    stopClockArm();            // stop clock arm motion

    writeAirLEDs(0);           // empty air display
    showTarget(0);             // all target LEDs off
    startWelcomeTune();        // play the welcome tune
}

// handle one event from the framework and call the matching controller or state machine
// case with no action written in them shared with the first below it that has action
void executeService(struct Event event)
{
    if(game.result == IN_PROGRESS)                                                               // # IF a game is in progress
        updateAir(readTimer2());                                                                 // subtract air used since the last update (also records elapsed game seconds)

    // send event to the related state machine or do some action. service = router.
    switch(event.type)
    {
        case LEVER_REACHED_MINIMUM:
        case LEVER_REACHED_MAXIMUM:
            runPumpStateMachine(event);                                                          // pass the lever endpoint to the pump state machine
            break;

        case HAND_PRESENT:
        case HAND_CHANGED:
        case HAND_REMOVED:
            game.handDistance = event.value;                                                     // hand distance in cm, 0 when absent
            runGameStateMachine(event);
            break;

        case BALL_SAMPLE_READY:
        case REPOSITION_TIMEOUT:
        case HOLDING_TIMEOUT:
            runCycleStateMachine(event);                                                         // check the target or advance the round timer state
            break;

        case BALL_HEIGHT_READY:
            if(readTimer2() - event.time <= 2 * HEIGHT_SAMPLE_US)                                // # IF the ball sample is at most two sampling periods old
                controlBallHeight(event.value, event.time);                                      // use the sample distance and its timestamp
            else
                skipBallHeightSample(readTimer2());                                              // skip stale distance and keep the fan command
            break;

        case FAN_RPM_READY:
            game.fanRPM = event.value;                                                           // save measured fan RPM
            if(fanState == FAN_SPOOLING || fanState == FAN_HOLDING || fanState == FAN_TRACKING)  // # IF the fan is under speed control
                game.fanDuty = updateFanRPM(game.fanRPM);                                        // adjust PWM using tach feedback

            if(fanState == FAN_SPOOLING)                                                         // # IF the fan is spinning up
                checkSpoolUp(game.fanRPM, event.time);                                           // check speed and countdown before starting play
            break;

        case FAN_SPOOLED:
        case FAN_SPOOL_FAILED:
            runGameStateMachine(event);                                                          // let the game handle startup success or failure
            break;

        case MOTOR_CONTROL_TICK:
            if(readGameState() != WELCOME && !updateClockArm(readTimer2()))                      // # IF the active clock arm update reports a fault
                queEvent(MOTOR_FAULT, 0);                                                        // report the motor fault to the game
            break;

        case MOTOR_FAULT:
            game.motorFault = 1;                                                                 // save the fault for status
            runGameStateMachine(event);
            break;

        case MOTOR_HOME_CHANGED:
            game.motorAtHome = event.value;                                                      // 1 when the START sensor is blocked
            runGameStateMachine(event);
            break;

        case MOTOR_END_CHANGED:
            runGameStateMachine(event);
            break;

        case START_BUTTON_PRESSED:
            startPressCount++;                                                                   // count presses for the serial display
            runGameStateMachine(event);
            break;

        case ROUND_PASSED:
        case ROUND_FAILED:
        case PUMP_COMPLETE:
        case GAME_TIMEOUT:
        case STOP_REQUESTED:
            runGameStateMachine(event);                                                          // pass the round result, pump stroke or stop request to the game
            break;

        case STATUS_TIMEOUT:
            printGameStatus();
            break;

        case HELP_REQUESTED:
            printGameInstruction();
            break;

        case QUEUE_OVERFLOW:
            runGameStateMachine(event);                                                          // let the game handle the lost event sequence
            break;

        case NO_EVENT:
        default:
            break;
    }
}

// subtract air used by the fan and update elapsed game time
static void updateAir(uint32_t now)
{
    uint64_t used = (uint64_t)readFanDuty() * (now - lastAirTime);           // applied PWM duty × elapsed us
    lastAirTime = now;                                                       // start the next air interval here
    game.elapsedSeconds = (now - gameStartTime) / 1000000;                   // whole seconds since play started

    if(used == 0 || airRemaining == 0) return;                               // # IF no air was used or the tank is empty, skip subtraction

    uint32_t previousLEDs = airLEDCount();                                   // save the lit LED count before charging air

    if(used >= airRemaining)                                                 // # IF this interval used all remaining air
    {
        airRemaining = 0;
        game.airLevel = 0;
        stopHeightControl();                                                 // stop the fan when the tank runs dry
    }
    else
    {
        airRemaining -= used;                                                // charge this interval to the tank
        while(airRemaining <= (game.airLevel - 1) * AIR_BUDGET_PER_PERCENT)  // lower the displayed percent as each threshold is crossed
            game.airLevel--;
    }

    if(airLEDCount() != previousLEDs) writeAirLEDs(airLEDCount());           // # IF the lit count changed, update the air LEDs
}

// count a pump stroke and refill one LED of air after enough strokes
void addAir(void)
{
    game.pumpCount = game.pumpCount + 1;                                    // count one completed stroke

    if(game.pumpCount >= PUMPS_PER_AIR_LED)                                 // # IF enough strokes have filled one LED of air
    {
        game.pumpCount = 0;                                                 // start counting toward the next LED
        airRemaining += AIR_PER_LED * AIR_BUDGET_PER_PERCENT;               // refill the PWM-time budget

        if(airRemaining > AIR_FULL_BUDGET) airRemaining = AIR_FULL_BUDGET;  // # IF the refill exceeds tank capacity, cap it at full

        game.airLevel = game.airLevel + AIR_PER_LED;

        if(game.airLevel > AIR_MAXIMUM)                                     // # IF the displayed percentage exceeds full
        {
            game.airLevel = AIR_MAXIMUM;                                    // show a full tank
        }

        writeAirLEDs(airLEDCount());                                        // light the refilled air LEDs
        applyGameFan();                                                     // allow fan control to resume with air available
    }
}

// convert air remaining in percent to the number of lit LEDs
static uint32_t airLEDCount(void)
{
    return (game.airLevel + AIR_PER_LED - 1) / AIR_PER_LED;  // round up so any air left lights at least one LED
}

// update the ball height command from the hand distance
void updateFan(uint32_t handDistance)
{
    game.handDistance = handDistance;  // save hand distance in cm
    applyGameFan();                    // recalculate the ball height command
}

// set the ball height from the hand position and check whether the fan can run
static void applyGameFan(void)
{
    game.requestedBallMm = game.result == IN_PROGRESS ? handToBallDistanceMm(game.handDistance) : 0;  // hand distance to ball distance in mm, 0 outside play

    if(game.result != IN_PROGRESS || airRemaining == 0) stopHeightControl();                          // # IF game ended or tank is empty, stop the fan
    else if(game.requestedBallMm == 0) holdSpoolSpeed();                                              // # IF there is no hand command, hold spool RPM

    game.fanDuty = readFanDuty();                                                                     // save actual duty for status
}

// adjust fan RPM to move the ball to the height set by the hand
static void controlBallHeight(uint32_t mm, uint32_t now)
{
    game.ballDistance = (mm + 5) / 10;                                                                    // round measured distance to cm for serial status

    if(!game.requestedBallMm || !airRemaining || fanState == FAN_FAULT) return;                           // # IF no height command, no air or fan fault, skip this reading

    if(fanState == FAN_IDLE || fanState == FAN_HOLDING)                                                   // # IF starting height control from idle or fixed RPM
    {
        if(mm < BALL_TOP_COMMAND_MM) return;                                                              // # IF distance is zero or too close to the sensor, wait

        lastTach = lastValidBall = lastSafeBall = now;                                                    // start the RPM and distance timeouts here
        fanState = FAN_TRACKING;                                                                          // let ball height set fan RPM
    }

    if(mm) lastValidBall = now;                                                                           // # IF distance is valid, save its sample time

    if(mm >= BALL_TOP_COMMAND_MM) lastSafeBall = now;                                                     // # IF the ball is at or below the upper height limit, save the time

    if(now - lastValidBall >= 300000 || (mm && now - lastSafeBall >= 40000 && mm < BALL_TOP_COMMAND_MM))  // # IF ball missing for 300 ms or above the upper limit for 40 ms
    {
        stopHeightControl();                                                                              // turn off the fan and reset height control
        return;                                                                                           // skip the RPM update for this reading
    }

    if(game.fanRPM) lastTach = now;                                                                       // # IF the stored RPM is nonzero, refresh the tach time

    if(fanState == FAN_TRACKING)                                                                          // # IF the fan is tracking ball height
    {
        if(now - lastTach >= 4000000)                                                                     // # IF no nonzero RPM for 4 s
        {
            stopHeightControl();                                                                          // turn off the fan
            fanState = FAN_FAULT;                                                                         // flag the tach fault
        }
        else if(mm >= BALL_TOP_COMMAND_MM)                                                                // # IF ball distance is within the control range
        {
            uint32_t rpm = requestHeightRPM(game.requestedBallMm, mm, game.fanRPM, now,                   // calculate RPM from commanded and measured distance
                                            readFanDuty() >= FAN_DUTY_SCALE);                             // tell the controller when PWM is already at full duty
            game.fanDuty = setFanTargetRPM(rpm);                                                          // send the new speed to the fan controller
        }
        else
        {
            skipBallHeightSample(now);                                                                    // skip this distance and keep the previous speed command
        }
    }
}

// spin up the fan and start the countdown beeps
void startSpoolUp(void)
{
    resetBallHeightControl();                       // clear height error before startup
    fanState = FAN_SPOOLING;

    spoolStartTime = readTimer2();                  // start countdown and timeout from this time
    spoolReadyCount = 0;                            // start a new RPM confirmation count
    atSpeed = 0;                                    // wait for speed confirmation

    game.fanDuty = setFanTargetRPM(FAN_SPOOL_RPM);  // request startup RPM
    startCountdownBeeps();                          // start the audible countdown
}

// check whether the fan reached speed and the countdown finished
static void checkSpoolUp(uint32_t rpm, uint32_t now)
{
    if(atSpeed == 0)                                                                         // # IF startup speed has yet to be confirmed
    {
        if(rpm >= FAN_SPOOL_READY_RPM && rpm <= FAN_TACH_MAX_VALID_RPM) spoolReadyCount++;  // # IF tach RPM is in the ready range, count this reading
        else spoolReadyCount = 0;                                                           // restart the count after a missed reading

        if(spoolReadyCount >= FAN_SPOOL_READY_SAMPLES) atSpeed = 1;                         // # IF 3 readings in a row meet the speed threshold, mark ready
    }

    if(atSpeed != 0 && now - spoolStartTime >= FAN_COUNTDOWN_US)                            // # IF speed is confirmed and the countdown is over
    {
        fanState = FAN_HOLDING;                                                             // keep spool RPM until a hand command arrives
        queEvent(FAN_SPOOLED, 0);                                                           // signal that play can start
    }
    else if(atSpeed == 0 && now - spoolStartTime >= FAN_SPOOL_TIMEOUT_US)                   // # IF the fan missed the startup speed deadline
    {
        stopHeightControl();                                                                // turn off fan PWM
        queEvent(FAN_SPOOL_FAILED, 0);                                                      // report startup failure to the game
    }
}

// hold the fan at spool speed until height control takes over
static void holdSpoolSpeed(void)
{
    if(fanState != FAN_HOLDING)                     // # IF entering spool-speed hold
    {
        resetBallHeightControl();                   // clear height error from the last target
        fanState = FAN_HOLDING;                     // hold a fixed RPM
    }

    game.fanDuty = setFanTargetRPM(FAN_SPOOL_RPM);  // set spool RPM and save the applied duty
}

// turn off fan PWM and reset the ball height controller
static void stopHeightControl(void)
{
    game.fanDuty = setFanTargetRPM(0);  // zero RPM turns off PWM
    fanState = FAN_IDLE;
    resetBallHeightControl();           // discard the previous height correction
}

// move the clock arm back to its start sensor
void startHoming(void)
{
    refreshSensors();            // request fresh clock and input readings
    game.motorFault = 0;
    homeClockArm(readTimer2());  // start the return move
}

// fill the air tank and start the clock arm for a new game
void startGame(uint32_t now)
{
    game.handDistance = readQualifiedHandDistance();                     // start with the confirmed hand distance in cm
    game.pumpCount = 0;
    game.airLevel = AIR_AT_START;
    airRemaining = AIR_AT_START * AIR_BUDGET_PER_PERCENT;                // convert starting air percent to a PWM-time budget

    gameStartTime = now;
    lastAirTime = gameStartTime;                                         // start charging air when play begins
    writeAirLEDs(airLEDCount());                                         // show the starting air level

    game.motorFault = 0;
    startClockArm(now);                                                  // start the timed arm sweep
    game.elapsedSeconds = 0;
    game.result = IN_PROGRESS;

    resetBallHeightControl();                                            // clear height error for this game
    game.ballDistance = calculateBallDistanceMm(readBallSensor()) / 10;  // initial ball distance in cm
    refreshSensors();
    applyGameFan();                                                      // apply the hand command and air level
}

// light the target LED and play its beep pattern, 0 turns all targets off
void showTarget(uint32_t number)
{
    writeTargetLED(1, number == 1);  // top LED
    writeTargetLED(2, number == 2);  // middle LED
    writeTargetLED(3, number == 3);  // bottom LED

    if(number != 0)                  // # IF a target LED was selected
    {
        startTargetBeeps(number);    // top = 3 beeps, middle = 2, bottom = 1
    }
}

// save the result, stop the fan and clock arm, and turn off the LEDs
void stopGame(enum GameResult result)
{
    refreshSensors();                         // request fresh sensor readings for the next state
    game.pumpCount = 0;
    airRemaining = 0;
    game.airLevel = 0;

    game.result = result;
    applyGameFan();                           // turn off the fan for the saved end result
    stopClockArm();                           // stop the arm at its current position
    writeAirLEDs(0);
    showTarget(0);

    if(result == WON) startWinTune();         // # IF won, play the win tune
    else if(result == LOST) startLoseTune();  // # IF lost, play the lose tune
    else startWelcomeTune();                  // return to the welcome tune after a stop or error
}

// read the current game status
const struct GameStatus * readGameStatus(void)
{
    return &game;
}




////////////// FOR DEBUG AND TRACKING ////////////////////////////




// print the round, sensor readings and outputs over serial
void printGameStatus(void)
{
    const struct TargetStatus * target;

    if(beginSerialMessage() == 0)                                                                       // # IF the serial buffer is busy
    {
        return;                                                                                         // skip this status report
    }

    target = readTargetCurrent();                                                                       // read the current target and round score

    if(readGameState() == PLAYING)                                                                      // # IF the game is playing
    {
        writeSerialText("Round: ");
        writeSerialNumber(target->roundNumber);
        writeSerialText("/");
        writeSerialNumber(TARGET_ROUND_COUNT);

        if(readCycleState() == REPOSITIONING)                                                           // # IF the ball is in the reposition period
        {
            writeSerialText(" REPOSITION");
        }
        else
        {
            writeSerialText(" HOLD");
        }

        writeSerialText(" | targetLED_");
        writeSerialNumber(target->activeLED);
        writeSerialText(": ");
        writeSerialNumber(target->distance);
        writeSerialText(" cm | Ball: ");

        if(game.ballDistance == 0)                                                                      // # IF the ball distance is unavailable
        {
            writeSerialText("out of range");
        }
        else
        {
            writeSerialNumber(game.ballDistance);
            writeSerialText(" cm");
        }

        writeSerialText(" | In range: ");
        writeSerialNumber(target->timeInRange / 1000);                                                  // time held in range, in ms
        writeSerialText("/");
        writeSerialNumber(TARGET_REQUIRED_TIME_US / 1000);                                              // required hold time, in ms
        writeSerialText(" ms");
    }
    else
    {
        printGameResult();
        writeSerialText(" | Ball: ");
        uint32_t ballMm = calculateBallDistanceMm(readFilteredBallSensor());
        if(ballMm) printDistanceCm(ballMm);                                                             // # IF the filtered ball distance is valid, print it in cm
        else writeSerialText("out of range");

        if(readGameState() == SPOOLING)                                                                 // # IF the fan is spinning up
            writeSerialText(" | SPOOLING fan to 4000 RPM");
        else if(readGameState() == HOMING)                                                              // # IF the clock arm is returning to START
            writeSerialText(" | HOMING");
        else if(readStartButton())                                                                      // # IF the start button is pressed
            writeSerialText(" | PF15=0 (pressed)");
        else
            writeSerialText(" | PF15=1 (released)");

        if(readGameState() == WELCOME && !game.motorAtHome) writeSerialText(" | Press START to home");  // # IF waiting away from START, show the homing prompt
    }

    if(game.result == IN_PROGRESS || game.result == WON || game.result == LOST)                         // # IF playing or finished with a score
    {
        writeSerialText(" | Captures: ");
        writeSerialNumber(target->roundsPassed);
        writeSerialText("/");
        writeSerialNumber(TARGET_ROUND_COUNT);
    }

    if(game.motorFault) writeSerialText(" | Clock arm fault");                                          // # IF the clock arm reported a fault, show it

    writeSerialText(" | START presses=");
    writeSerialNumber(startPressCount);
    writeSerialText(" | Hand: ");

    if(game.handDistance == 0)                                                                          // # IF the hand is out of range
    {
        writeSerialText("out of range");
    }
    else
    {
        writeSerialNumber(game.handDistance);
        writeSerialText(" cm");
    }

    if(readGameState() == PLAYING)                                                                      // # IF playing, show height and RPM commands
    {
        writeSerialText(" | Ball request: ");
        if(game.requestedBallMm) printDistanceCm(game.requestedBallMm);                                 // # IF a height was requested, print it in cm
        else writeSerialText("off");

        writeSerialText(" | Fan request: ");
        writeSerialNumber(readFanTargetRPM());
        writeSerialText(" RPM");

        if(fanState == FAN_FAULT) writeSerialText(" (tach timeout)");                                   // # IF tach feedback timed out, show the fan fault
    }

    writeSerialText(" | Pump: ");
    writeSerialNumber(game.pumpCount);
    writeSerialText("/");
    writeSerialNumber(PUMPS_PER_AIR_LED);
    writeSerialText(" | Time: ");
    writeSerialNumber(game.elapsedSeconds);
    writeSerialText(" s | Air: ");
    writeSerialNumber(game.airLevel);
    writeSerialText("% | LEDs: ");
    writeSerialNumber(airLEDCount());
    writeSerialText("/");
    writeSerialNumber(AIR_LED_COUNT);
    writeSerialText(" | PWM: ");
    writeSerialNumber(game.fanDuty / 10);                                                               // duty scale 0–1000 to percent
    writeSerialText("% | RPM: ");

    if(FAN_TACH_CONNECTED != 0)                                                                         // # IF tach feedback is configured
    {
        writeSerialNumber(game.fanRPM);
    }
    else
    {
        writeSerialText("not connected");
    }

    writeSerialText("\r\n");
}

// print the result saved at the end of the game
static void printGameResult(void)
{
    switch(game.result)
    {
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
        default:
            writeSerialText("WELCOME");
            break;
    }
}

// print a distance in cm with one decimal place
static void printDistanceCm(uint32_t distanceMm)
{
    writeSerialNumber(distanceMm / 10);  // whole cm
    writeSerialText(".");
    writeSerialNumber(distanceMm % 10);  // tenths of a cm
    writeSerialText(" cm");
}

// print the controls and game settings over serial
void printGameInstruction(void)
{
    if(beginSerialMessage() == 0)  // # IF the serial buffer is busy
    {
        return;                    // skip this instruction message
    }

    writeSerialText("Air Levitation Tower\r\n");
    writeSerialText("Press the external button at HOME to play, or away from HOME to return. Serial: p=pump, t=stop clock arm, x=stop, ?=help\r\n");

    writeSerialText("Full strokes per +");
    writeSerialNumber(AIR_PER_LED);
    writeSerialText("% air: ");
    writeSerialNumber(PUMPS_PER_AIR_LED);

    writeSerialText(". Rounds: ");
    writeSerialNumber(TARGET_ROUND_COUNT);
    writeSerialText(". Release and press START for a new game.\r\n");
}
