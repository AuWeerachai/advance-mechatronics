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

static struct GameStatus game;
static uint32_t startPressCount;
// FAN_SPOOLING: game start, spinning up to FAN_SPOOL_RPM.
// FAN_HOLDING:  holding FAN_SPOOL_RPM (no hand detected, or waiting for the game to start).
// FAN_TRACKING: ball height control from the hand zone.
static enum { FAN_IDLE, FAN_SPOOLING, FAN_HOLDING, FAN_TRACKING, FAN_FAULT } fanState;
static uint32_t lastTach, lastValidBall, lastSafeBall;
static uint32_t spoolStartTime, spoolReadyCount;
static uint32_t atSpeed; // 1 once the fan has reached 4000 RPM during the countdown.
static uint32_t lastAirTime;
static uint64_t airRemaining;
static uint32_t gameStartTime;

static uint32_t airLEDCount(void)
{
    // Keep the last LED lit while there is any air in the tank.
    return (game.airLevel + AIR_PER_LED - 1) / AIR_PER_LED;
}

static void stopHeightControl(void)
{
    game.fanDuty = setFanTargetRPM(0);
    fanState = FAN_IDLE;
    resetBallHeightControl();
}

static void holdSpoolSpeed(void)
{
    // Keep the fan spinning at the start speed instead of stopping it.
    if(fanState != FAN_HOLDING)
    {
        resetBallHeightControl();
        fanState = FAN_HOLDING;
    }
    game.fanDuty = setFanTargetRPM(FAN_SPOOL_RPM);
}

static void applyGameFan(void)
{
    game.requestedBallMm = game.result == IN_PROGRESS ? handToBallDistanceMm(game.handDistance) : 0;
    if(game.result != IN_PROGRESS || airRemaining == 0) stopHeightControl(); // Game over or out of air.
    else if(game.requestedBallMm == 0) holdSpoolSpeed();                    // No hand: hold 4000 RPM.
    game.fanDuty = readFanDuty();
}

void startSpoolUp(void)
{
    resetBallHeightControl();
    fanState = FAN_SPOOLING;
    spoolStartTime = readTimer2();
    spoolReadyCount = 0;
    atSpeed = 0;
    game.fanDuty = setFanTargetRPM(FAN_SPOOL_RPM);
    startCountdownBeeps(); // Stops the welcome tune and beeps "3, 2, 1".
}

// Called for each tach reading while spooling.
// The game starts when BOTH are true:
//   - the "3, 2, 1" countdown is over (FAN_COUNTDOWN_US after START), and
//   - the fan has reached 4000 RPM (so the ball is already in the air).
static void checkSpoolUp(uint32_t rpm, uint32_t now)
{
    if(atSpeed == 0)
    {
        if(rpm >= FAN_SPOOL_READY_RPM && rpm <= FAN_TACH_MAX_VALID_RPM) spoolReadyCount++;
        else spoolReadyCount = 0;
        if(spoolReadyCount >= FAN_SPOOL_READY_SAMPLES) atSpeed = 1;
    }

    if(atSpeed != 0 && now - spoolStartTime >= FAN_COUNTDOWN_US)
    {
        fanState = FAN_HOLDING;   // Keep 4000 RPM until height control takes over.
        queEvent(FAN_SPOOLED, 0); // Game starts: air LEDs come on.
    }
    else if(atSpeed == 0 && now - spoolStartTime >= FAN_SPOOL_TIMEOUT_US)
    {
        stopHeightControl();
        queEvent(FAN_SPOOL_FAILED, 0);
    }
}

static void controlBallHeight(uint32_t mm, uint32_t now)
{
    game.ballDistance = (mm + 5) / 10;
    if(!game.requestedBallMm || !airRemaining || fanState == FAN_FAULT) return;
    if(fanState == FAN_IDLE || fanState == FAN_HOLDING)
    {
        if(mm < BALL_TOP_COMMAND_MM) return;
        // Start height control right away; the height PID picks the first fan speed.
        lastTach = lastValidBall = lastSafeBall = now;
        fanState = FAN_TRACKING;
    }
    if(mm) lastValidBall = now;
    if(mm >= BALL_TOP_COMMAND_MM) lastSafeBall = now;
    if(now - lastValidBall >= 300000U || (mm && now - lastSafeBall >= 40000U && mm < BALL_TOP_COMMAND_MM))
    {
        stopHeightControl();
        return;
    }
    if(game.fanRPM) lastTach = now;
    if(fanState == FAN_TRACKING)
    {
        if(now - lastTach >= 4000000U)
        {
            stopHeightControl();
            fanState = FAN_FAULT;
        }
        else if(mm >= BALL_TOP_COMMAND_MM)
        {
            uint32_t rpm = requestHeightRPM(game.requestedBallMm, mm, game.fanRPM, now,
                                            readFanDuty() >= FAN_DUTY_SCALE);
            game.fanDuty = setFanTargetRPM(rpm);
        }
        else
        {
            skipBallHeightSample(now);
        }
    }
}

const struct GameStatus * readGameStatus(void)
{
    return &game;
}

void initServices(void)
{
    startPressCount = 0;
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
    game.queueErrors = 0;
    game.fanRPM = 0;
    game.motorFault = 0;
    game.result = NOT_STARTED;
    initFanControl();
    stopHeightControl();
    stopClockArm();
    writeAirLEDs(0);
    showTarget(0);
    startWelcomeTune(); // WELCOME phase sound.
}

void showTarget(uint32_t number)
{
    // During play, illuminate the selected target regardless of the ball position.
    writeTargetLED(1, number == 1);
    writeTargetLED(2, number == 2);
    writeTargetLED(3, number == 3);
    if(number != 0)
    {
        startTargetBeeps(number); // Beep the LED number, then play the ball-height tone.
    }
}

void startHoming(void)
{
    refreshSensors();
    game.motorFault = 0;
    homeClockArm(readTimer2());
}

void startGame(uint32_t now)
{
    game.handDistance = readQualifiedHandDistance();
    game.pumpCount = 0;
    game.airLevel = AIR_AT_START;
    airRemaining = AIR_AT_START * AIR_BUDGET_PER_PERCENT;
    gameStartTime = now;
    lastAirTime = gameStartTime;
    writeAirLEDs(airLEDCount());
    game.motorFault = 0;
    startClockArm(now);
    game.elapsedSeconds = 0;
    game.result = IN_PROGRESS;
    resetBallHeightControl(); // Fan keeps spinning at 4000 RPM; height control starts from there.
    game.ballDistance = calculateBallDistanceMm(readBallSensor()) / 10;
    refreshSensors();
    applyGameFan();
}

void stopGame(enum GameResult result)
{
    refreshSensors();
    game.pumpCount = 0;
    airRemaining = 0;
    game.airLevel = 0;
    game.result = result;
    applyGameFan();
    stopClockArm();
    writeAirLEDs(0);
    showTarget(0);
    // End-of-game sound: win or lose tune (each then returns to the welcome tune).
    if(result == WON) startWinTune();
    else if(result == LOST) startLoseTune();
    else startWelcomeTune(); // Stopped or error: straight back to the welcome tune.
}

void addAir(void)
{
    game.pumpCount = game.pumpCount + 1;
    if(game.pumpCount >= PUMPS_PER_AIR_LED)
    {
        game.pumpCount = 0;
        airRemaining += AIR_PER_LED * AIR_BUDGET_PER_PERCENT;
        if(airRemaining > AIR_FULL_BUDGET) airRemaining = AIR_FULL_BUDGET;
        game.airLevel = game.airLevel + AIR_PER_LED;
        if(game.airLevel > AIR_MAXIMUM)
        {
            game.airLevel = AIR_MAXIMUM;
        }
        writeAirLEDs(airLEDCount());
        applyGameFan();
    }
}

void updateFan(uint32_t handDistance)
{
    game.handDistance = handDistance;
    applyGameFan();
}

static void updateAir(uint32_t now)
{
    // Charge the PWM that was actually applied during the preceding interval.
    uint64_t used = (uint64_t)readFanDuty() * (now - lastAirTime);
    lastAirTime = now;
    game.elapsedSeconds = (now - gameStartTime) / 1000000U;
    if(used == 0 || airRemaining == 0) return;

    uint32_t previousLEDs = airLEDCount();
    if(used >= airRemaining)
    {
        airRemaining = 0;
        game.airLevel = 0;
        stopHeightControl();
    }
    else
    {
        airRemaining -= used;
        while(airRemaining <= (game.airLevel - 1U) * AIR_BUDGET_PER_PERCENT)
            game.airLevel--;
    }
    if(airLEDCount() != previousLEDs) writeAirLEDs(airLEDCount());
}

void printGameInstruction(void)
{
    if(beginSerialMessage() == 0)
    {
        return;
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

static void printDistanceCm(uint32_t distanceMm)
{
    writeSerialNumber(distanceMm / 10);
    writeSerialText(".");
    writeSerialNumber(distanceMm % 10);
    writeSerialText(" cm");
}

void printGameStatus(void)
{
    const struct TargetStatus * target;

    if(beginSerialMessage() == 0)
    {
        return; // Keep servicing the game if a previous message is still pending.
    }
    target = readTargetCurrent();
    if(readGameState() == PLAYING)
    {
        writeSerialText("Round: ");
        writeSerialNumber(target->roundNumber);
        writeSerialText("/");
        writeSerialNumber(TARGET_ROUND_COUNT);
        if(readCycleState() == REPOSITIONING)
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
        if(game.ballDistance == 0)
        {
            writeSerialText("out of range");
        }
        else
        {
            writeSerialNumber(game.ballDistance);
            writeSerialText(" cm");
        }
        writeSerialText(" | In range: ");
        writeSerialNumber(target->timeInRange / 1000);
        writeSerialText("/");
        writeSerialNumber(TARGET_REQUIRED_TIME_US / 1000);
        writeSerialText(" ms");
    }
    else
    {
        printGameResult();
        writeSerialText(" | Ball: ");
        uint32_t ballMm = calculateBallDistanceMm(readFilteredBallSensor());
        if(ballMm) printDistanceCm(ballMm);
        else writeSerialText("out of range");
        if(readGameState() == SPOOLING)
            writeSerialText(" | SPOOLING fan to 4000 RPM");
        else if(readGameState() == HOMING)
            writeSerialText(" | HOMING");
        else if(readStartButton())
            writeSerialText(" | PF15=0 (pressed)");
        else
            writeSerialText(" | PF15=1 (released)");
        if(readGameState() == WELCOME && !game.motorAtHome) writeSerialText(" | Press START to home");
    }
    if(game.result == IN_PROGRESS || game.result == WON || game.result == LOST)
    {
        writeSerialText(" | Captures: ");
        writeSerialNumber(target->roundsPassed);
        writeSerialText("/");
        writeSerialNumber(TARGET_ROUND_COUNT);
    }
    if(game.motorFault) writeSerialText(" | Clock arm fault");
    writeSerialText(" | START presses=");
    writeSerialNumber(startPressCount);
    writeSerialText(" | Hand: ");
    if(game.handDistance == 0)
    {
        writeSerialText("out of range");
    }
    else
    {
        writeSerialNumber(game.handDistance);
        writeSerialText(" cm");
    }
    if(readGameState() == PLAYING)
    {
        writeSerialText(" | Ball request: ");
        if(game.requestedBallMm) printDistanceCm(game.requestedBallMm);
        else writeSerialText("off");
        writeSerialText(" | Fan request: ");
        writeSerialNumber(readFanTargetRPM());
        writeSerialText(" RPM");
        if(fanState == FAN_FAULT) writeSerialText(" (tach timeout)");
    }
#if PRINT_SENSOR_DEBUG
    writeSerialText(" | ADC hand=");
    writeSerialNumber(readHandSensor());
    writeSerialText(" ball=");
    writeSerialNumber(readBallSensor());
    writeSerialText(" filtered=");
    writeSerialNumber(readFilteredBallSensor());
    writeSerialText(" lever=");
    writeSerialNumber(readLeverSensor());
    writeSerialText(" | Clock START=");
    writeSerialNumber(game.motorAtHome);
    writeSerialText(" END=");
    writeSerialNumber(game.motorAtEnd);
#endif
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
    writeSerialNumber(game.fanDuty / 10);
    writeSerialText("% | RPM: ");
    if(FAN_TACH_CONNECTED != 0)
    {
        writeSerialNumber(game.fanRPM);
    }
    else
    {
        writeSerialText("not connected");
    }
    writeSerialText("\r\n");
}


void executeService(struct Event event)
{
    if(game.result == IN_PROGRESS) updateAir(readTimer2());
    switch(event.type)
    {
        case LEVER_REACHED_MINIMUM:
        case LEVER_REACHED_MAXIMUM:
            runPumpStateMachine(event);
            break;

        case HAND_PRESENT:
        case HAND_CHANGED:
        case HAND_REMOVED:
            game.handDistance = event.value;
            runGameStateMachine(event);
            break;

        case BALL_SAMPLE_READY:
        case REPOSITION_TIMEOUT:
        case HOLDING_TIMEOUT:
            runCycleStateMachine(event);
            break;

        case BALL_HEIGHT_READY:
            if(readTimer2() - event.time <= 2U * HEIGHT_SAMPLE_US)
                controlBallHeight(event.value, event.time);
            else
                skipBallHeightSample(readTimer2()); // Too old to use: skip it, keep the fan running.
            break;

        case FAN_RPM_READY:
            game.fanRPM = event.value;
            if(fanState == FAN_SPOOLING || fanState == FAN_HOLDING || fanState == FAN_TRACKING)
                game.fanDuty = updateFanRPM(game.fanRPM);
            if(fanState == FAN_SPOOLING)
                checkSpoolUp(game.fanRPM, event.time);
            break;

        case FAN_SPOOLED:
        case FAN_SPOOL_FAILED:
            runGameStateMachine(event);
            break;

        case MOTOR_CONTROL_TICK:
            if(readGameState() != WELCOME && !updateClockArm(readTimer2()))
                queEvent(MOTOR_FAULT, 0);
            break;
        case MOTOR_FAULT:
            game.motorFault = 1;
            runGameStateMachine(event);
            break;
        case MOTOR_HOME_CHANGED:
            game.motorAtHome = event.value;
            runGameStateMachine(event);
            break;

        case MOTOR_END_CHANGED:
            game.motorAtEnd = event.value;
            runGameStateMachine(event);
            break;

        case START_BUTTON_PRESSED:
            startPressCount++;
            runGameStateMachine(event);
            break;
        case ROUND_PASSED:
        case ROUND_FAILED:
        case PUMP_COMPLETE:
        case GAME_TIMEOUT:
        case STOP_REQUESTED:
            runGameStateMachine(event);
            break;

        case STATUS_TIMEOUT:
            printGameStatus();
            break;

        case HELP_REQUESTED:
            printGameInstruction();
            break;

        case QUEUE_OVERFLOW:
            game.queueErrors = game.queueErrors + 1;
            runGameStateMachine(event);
            break;

        case NO_EVENT:
        default:
            break;
    }
}
