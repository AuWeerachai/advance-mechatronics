#include "config_output.h"
#include "ball_height_control.h"
#include "config_sensor.h"
#include "game_services.h"
#include "game_stateMachine.h"
#include "game_config.h"
#include "motor.h"
#include "fan_control.h"
#include "serial.h"
#include "sensors.h"
#include "led.h"
#include "sounds.h"
#include "stm32f446xx_timer_mort.h"

static struct GameStatus game;
static enum { FAN_IDLE, FAN_SPINUP, FAN_TRACKING, FAN_FAULT } fanState;
static uint32_t spinStart, lastUnsettled, lastTach, lastValidBall, lastSafeBall;
static uint32_t dutyLimit;

static void stopHeightControl(void)
{
    game.fanDuty = setFanTargetRPM(0);
    fanState = FAN_IDLE;
    resetBallHeightControl();
}

static void applyGameFan(void)
{
    game.requestedBallMm = game.result == IN_PROGRESS ? handToBallDistanceMm(game.handDistance) : 0;
    dutyLimit = game.airLevel * FAN_DUTY_SCALE / AIR_MAXIMUM;
    setFanDutyLimit(dutyLimit);
    if(game.requestedBallMm == 0 || dutyLimit == 0) stopHeightControl();
    game.fanDuty = readFanDuty();
}

static void controlBallHeight(uint32_t mm, uint32_t now)
{
    game.ballDistance = (mm + 5) / 10;
    if(!game.requestedBallMm || !dutyLimit || fanState == FAN_FAULT) return;
    if(fanState == FAN_IDLE)
    {
        if(mm < BALL_TOP_COMMAND_MM) return;
        spinStart = lastUnsettled = lastTach = lastValidBall = lastSafeBall = now;
        fanState = FAN_SPINUP;
        game.fanDuty = setFanTargetRPM(3500);
    }
    if(mm) lastValidBall = now;
    if(mm >= BALL_TOP_COMMAND_MM) lastSafeBall = now;
    if(now - lastValidBall >= 300000U || (mm && now - lastSafeBall >= 40000U && mm < BALL_TOP_COMMAND_MM))
    {
        stopHeightControl();
        return;
    }
    if(game.fanRPM) lastTach = now;
    if(fanState == FAN_SPINUP)
    {
        if(game.fanRPM < 3350 || game.fanRPM > 3650) lastUnsettled = now;
        if(now - lastUnsettled >= 300000U ||
           (game.fanRPM && readFanDuty() == dutyLimit && now - spinStart >= 1000000U))
            fanState = FAN_TRACKING;
        else if(now - spinStart >= 10000000U)
        {
            stopHeightControl();
            fanState = FAN_FAULT;
        }
    }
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
                                            readFanDuty() >= dutyLimit);
            game.fanDuty = setFanTargetRPM(rpm);
        }
    }
}

const struct GameStatus * readGameStatus(void)
{
    return &game;
}

void initServices(void)
{
    game.handDistance = 0;
    game.ballDistance = 0;
    game.requestedBallMm = 0;
    game.pumpCount = 0;
    game.airLevel = 0;
    game.elapsedSeconds = 0;
    game.fanDuty = 0;
    game.motorAtHome = 0;
    game.motorAtEnd = 1; // Wait for the first motor sensor event before accepting start.
    game.queueErrors = 0;
    game.fanRPM = 0;
    game.result = NOT_STARTED;
    initFanControl();
    stopHeightControl();
    writeMotorPower(0);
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

void startGame(void)
{
    game.handDistance = readQualifiedHandDistance();
    game.pumpCount = 0;
    game.airLevel = GAME_CONTROLLER_DEV ? AIR_MAXIMUM : AIR_AT_START;
    writeAirLEDs(game.airLevel / AIR_PER_LED);
    writeMotorPower(MOTOR_PLAY_POWER);
    game.elapsedSeconds = 0;
    game.result = IN_PROGRESS;
    stopHeightControl();
    game.ballDistance = calculateBallDistanceMm(readBallSensor()) / 10;
    refreshSensors();
    applyGameFan();
}

void stopGame(enum GameResult result)
{
    refreshSensors();
    game.pumpCount = 0;
    game.airLevel = 0;
    game.result = result;
    applyGameFan();
    writeMotorPower(0);
    writeAirLEDs(0);
    showTarget(0);
    startWelcomeTune(); // Back to WELCOME: play the welcome tune again.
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
        applyGameFan();
    }
}

void updateFan(uint32_t handDistance)
{
    game.handDistance = handDistance;
    applyGameFan();
}

void decayAir(uint32_t seconds)
{
    uint32_t airUsed;

    game.elapsedSeconds = game.elapsedSeconds + seconds;
    if(GAME_CONTROLLER_DEV) return;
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
    applyGameFan();
}

void printGameInstruction(void)
{
    if(beginSerialMessage() == 0)
    {
        return;
    }
    writeSerialText("Air Levitation Tower\r\n");
#if GAME_CONTROLLER_DEV
    writeSerialText("DEV: full air, untimed. Press START. x stops.\r\n");
    writeSerialText("D: time_us,hand_cm,command_mm,ball_mm,request_rpm,tach_rpm,pwm_per_1000,air_pct,fan_state,hand_adc\r\n");
    return;
#endif
    writeSerialText("Start: press the external button. Serial: p=pump, t=timeout, x=stop, ?=help\r\n");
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
        writeSerialText(" | Hand command: ");
        writeSerialNumber(game.requestedBallMm);
        writeSerialText(" mm | Fan request: ");
        writeSerialNumber(readFanTargetRPM());
        writeSerialText(" RPM");
        if(fanState == FAN_FAULT) writeSerialText(" (tach timeout)");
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

#if GAME_CONTROLLER_DEV
static void printControllerSample(uint32_t sampleTime, uint32_t ballMm)
{
    if(game.result != IN_PROGRESS || !beginSerialMessage()) return;
    const uint32_t values[] = {sampleTime, game.handDistance, game.requestedBallMm, ballMm,
                               readFanTargetRPM(), game.fanRPM, readFanDuty(), game.airLevel,
                               fanState, readHandSensor()};
    writeSerialText("D");
    for(uint32_t i = 0; i < sizeof(values) / sizeof(values[0]); i++)
    {
        writeSerialText(",");
        writeSerialNumber(values[i]);
    }
    writeSerialText("\r\n");
}
#endif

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
            runCycleStateMachine(event);
            break;

        case BALL_HEIGHT_READY:
            if(readTimer2() - event.time <= 2U * HEIGHT_SAMPLE_US)
                controlBallHeight(event.value, event.time);
            else
                stopHeightControl();
#if GAME_CONTROLLER_DEV
            printControllerSample(event.time, event.value);
#endif
            break;

        case FAN_RPM_READY:
            game.fanRPM = event.value;
            if(fanState == FAN_SPINUP || fanState == FAN_TRACKING)
                game.fanDuty = updateFanRPM(game.fanRPM);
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
            if(!GAME_CONTROLLER_DEV || game.result != IN_PROGRESS) printGameStatus();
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
