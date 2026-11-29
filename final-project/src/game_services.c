#include "config_output.h"
#include "config_sensor.h"
#include "game_services.h"
#include "game_stateMachine.h"
#include "game_config.h"
#include "motor.h"
#include "fan_control.h"
#include "serial.h"
#include "sensors.h"
#include "led.h"

static struct GameStatus game;

const struct GameStatus * readGameStatus(void)
{
    return &game;
}

void initServices(void)
{
    game.handDistance = 0;
    game.ballDistance = 0;
    game.pumpCount = 0;
    game.airLevel = 0;
    game.elapsedSeconds = 0;
    game.fanDuty = 0;
    game.motorAtHome = 0;
    game.motorAtEnd = 1; // Wait for the first motor sensor event before accepting start.
    game.queueErrors = 0;
    game.fanRPM = 0;
    game.result = NOT_STARTED;
    writeFanDuty(0);
    writeMotorPower(0);
    writeAirLEDs(0);
    showTarget(0);
}

void showTarget(uint32_t number)
{
    // During play, illuminate the selected target regardless of the ball position.
    writeTargetLED(1, number == 1);
    writeTargetLED(2, number == 2);
    writeTargetLED(3, number == 3);
}

void startGame(void)
{
    game.handDistance = calculateSharpDistanceCm(readHandSensor());
    game.pumpCount = 0;
    game.airLevel = AIR_AT_START;
    writeAirLEDs(game.airLevel / AIR_PER_LED);
    writeMotorPower(MOTOR_PLAY_POWER);
    game.elapsedSeconds = 0;
    game.result = IN_PROGRESS;
    game.ballDistance = calculateBallDistanceMm(readBallSensor()) / 10;
    refreshSensors();
    game.fanDuty = updateFanFromHand(game.handDistance, game.airLevel);
}

void stopGame(enum GameResult result)
{
    refreshSensors();
    game.pumpCount = 0;
    game.airLevel = 0;
    game.result = result;
    game.fanDuty = 0;
    writeFanDuty(0);
    writeMotorPower(0);
    writeAirLEDs(0);
    showTarget(0);
}

void addAir(void)
{
    game.pumpCount = game.pumpCount + 1;
    if(game.pumpCount >= PUMPS_PER_AIR_LED)
    {
        game.pumpCount = 0;
        game.airLevel = game.airLevel + AIR_PER_LED;
        if(game.airLevel > AIR_MAXIMUM)
        {
            game.airLevel = AIR_MAXIMUM;
        }
        writeAirLEDs(game.airLevel / AIR_PER_LED);
        game.fanDuty = updateFanFromHand(game.handDistance, game.airLevel);
    }
}

void updateFan(uint32_t handDistance)
{
    game.handDistance = handDistance;
    game.fanDuty = updateFanFromHand(game.handDistance, game.airLevel);
}

void decayAir(uint32_t seconds)
{
    uint32_t airUsed;

    game.elapsedSeconds = game.elapsedSeconds + seconds;
    airUsed = seconds * AIR_DRAIN_PER_SECOND;
    if(airUsed >= game.airLevel)
    {
        game.airLevel = 0;
    }
    else
    {
        game.airLevel = game.airLevel - airUsed;
    }
    writeAirLEDs(game.airLevel / AIR_PER_LED);
    game.fanDuty = updateFanFromHand(game.handDistance, game.airLevel);
}

void printGameInstruction(void)
{
    if(beginSerialMessage() == 0)
    {
        return;
    }
    writeSerialText("Air Levitation Tower\r\n");
    writeSerialText("Serial events: h=simulate start button, p=complete pump, t=timeout, x=stop, ?=help\r\n");
    writeSerialNumber(PUMPS_PER_AIR_LED);
    writeSerialText(" full pumps = +");
    writeSerialNumber(AIR_PER_LED);
    writeSerialText("% air. Rounds: ");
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
        case FAILED_REPOSITION:
            writeSerialText("FAILED: reposition");
            break;
        case FAILED_HOLD:
            writeSerialText("FAILED: hold");
            break;
        case FAILED_TIME:
            writeSerialText("FAILED: motor end/timeout");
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
        writeSerialNumber(game.ballDistance);
        writeSerialText(" cm | In range: ");
        writeSerialNumber(target->timeInRange / 1000);
        writeSerialText("/");
        writeSerialNumber(TARGET_REQUIRED_TIME_US / 1000);
        writeSerialText(" ms");
    }
    else
    {
        printGameResult();
    }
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
    writeSerialText(" | Pump: ");
    writeSerialNumber(game.pumpCount);
    writeSerialText("/");
    writeSerialNumber(PUMPS_PER_AIR_LED);
    writeSerialText(" | Time: ");
    writeSerialNumber(game.elapsedSeconds);
    writeSerialText(" s | Air: ");
    writeSerialNumber(game.airLevel);
    writeSerialText("% | LEDs: ");
    writeSerialNumber(game.airLevel / AIR_PER_LED);
    writeSerialText("/");
    writeSerialNumber(AIR_LED_COUNT);
    writeSerialText(" | RPM: ");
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
            game.ballDistance = calculateBallDistanceMm(readBallSensor()) / 10;
            runCycleStateMachine(event);
            break;

        case FAN_RPM_READY:
            game.fanRPM = event.value;
            break;

        case MOTOR_HOME_CHANGED:
            game.motorAtHome = event.value;
            break;

        case MOTOR_END_CHANGED:
            game.motorAtEnd = event.value;
            runGameStateMachine(event);
            break;

        case START_BUTTON_PRESSED:
        case ROUND_PASSED:
        case ROUND_FAILED:
        case PUMP_COMPLETE:
        case AIR_DECAY_TIMEOUT:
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
