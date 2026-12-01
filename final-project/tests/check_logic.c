#define _GNU_SOURCE
#include "config_output.h"
#include "fan_control.h"
#include "config_sensor.h"
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/mman.h>
#include "game_config.h"

#define main firmware_main
#include "../src/main.c"
#undef main

#define REG(a) (*(volatile uint32_t *)(uintptr_t)(a))
#define UART_SR REG(0x40004800)
#define UART_DR REG(0x40004804)

static uint32_t testTime, handReading, ballReading, leverReading;
static uint32_t startReading, endReading, fanCommand, initialization;
static uint32_t roundStart, txReady, buttonReading, buttonReadCount;
static char output[65536];
static size_t outputLength;

static uint32_t homeRequests;
void initSpeaker(void) {}
void playTone(uint32_t frequency) { (void)frequency; }
void stopSpeaker(void) {}
void initMotorEncoder(void) {}
void startClockArm(uint32_t now) { (void)now; writeMotorPower(0); }
void homeClockArm(uint32_t now) { (void)now; homeRequests++; writeMotorPower(0); }
void stopClockArm(void) { writeMotorPower(0); }
uint32_t updateClockArm(uint32_t now) { (void)now; return 1; }
void initTimer2(void) { assert(initialization == 0); initialization = 1; }
void initUSART3(void) { assert(initialization == 1); initialization = 2; }
void initFan(void) { assert(initialization == 2); initialization = 3; fanCommand = 0; }
static uint32_t airLEDCount;
static int32_t motorPower;
static uint32_t targetOutputs[3];
void initTargetLEDs(void) { for(uint32_t i=0;i<3;i++) targetOutputs[i]=0; }
void writeTargetLED(uint32_t number, uint32_t value) { assert(number>=1 && number<=3); targetOutputs[number-1]=value; }
void initAirLEDs(void) { airLEDCount = 0; }
void writeAirLEDs(uint32_t count) { assert(count <= 10); airLEDCount = count; }
void initMotor(void) { motorPower = 0; }
void writeMotorPower(int32_t power) { motorPower = power; }
void checkFanRPMEvent(void) {}
void initSensors(void) { assert(initialization == 3); initialization = 4; }
uint32_t readTimer2(void) { return testTime; }
uint32_t readStartButton(void)
{
    assert(readGameState() == WELCOME);
    buttonReadCount++;
    return buttonReading;
}
uint32_t readHandSensor(void) { return handReading ? SHARP_ADC_40_CM : 0; }
uint32_t readBallSensor(void) { return ballReading; }
uint32_t readLeverSensor(void) { return leverReading; }
uint32_t readClockStart(void) { return startReading; }
uint32_t readClockEnd(void) { return endReading; }
// Mock sensor classification here; check_sensor_noise.c exercises the real two-reading filter.
static uint32_t ballTarget;
void resetBallFilter(void) { ballTarget=0; }
uint32_t readBallTarget(void) { return ballTarget; }
uint32_t readFilteredBallSensor(void) { return ballReading; }
uint32_t updateGameBallFilter(uint32_t raw)
{
    ballTarget=0;
    const uint32_t cm[] = {TARGET_LED_1_DISTANCE_CM, TARGET_LED_2_DISTANCE_CM, TARGET_LED_3_DISTANCE_CM};
    for(uint32_t i=0;i<3;i++) if(raw==cm[i]) ballTarget=i+1;
    return ballTarget;
}
uint32_t calculateBallDistanceMm(uint32_t raw) { return raw*10; }
// Test hand behavior in cm; check_registers.c checks the actual ADC conversion.
uint32_t calculateSharpDistanceCm(uint32_t raw) { return raw ? handReading : 0; }
void writeFanDuty(uint32_t duty) { assert(duty <= 1000); fanCommand = duty; }

static void iteration(void)
{
    checkEvents();
    UART_SR = txReady ? 0x80 : 0; // Emulate RXNE clearing after a received byte is read.
    sendEvent();
    UART_DR = 0xFFFFFFFF;
    serviceSerialOutput();
    if(UART_DR != 0xFFFFFFFF)
    {
        assert(txReady && outputLength + 1 < sizeof(output));
        output[outputLength++] = (char)UART_DR;
        output[outputLength] = '\0';
    }
}

static void settle(void)
{
    for(unsigned int i = 0; i < 512; i++) iteration();
}

static void advance(uint32_t microseconds)
{
    testTime += microseconds;
    settle();
}

static void reset(uint32_t time)
{
    testTime = time;
    handReading = 0;
    buttonReading = 0;
    buttonReadCount = 0;
    ballReading = 40;
    leverReading = 0;
    startReading = 1;
    endReading = 0;
    fanCommand = 123;
    initialization = 0;
    outputLength = 0;
    output[0] = '\0';
    UART_SR = 0x80;
    txReady = 1;
    initProject();
    assert(initialization == 4);
    settle();
    assert(strstr(output, "external button"));
    assert(readGameState() == WELCOME && fanCommand == 0);
    assert(motorPower == 0 && airLEDCount == 0);
    assert(readGameStatus()->airLevel == 0);
    assert(airLEDCount == 0 && motorPower == 0);
    assert(readGameStatus()->motorAtHome == 1 && readGameStatus()->motorAtEnd == 0);
    outputLength = 0;
    output[0] = '\0';
}

static void simulateGameStart(uint32_t distance)
{
    handReading = distance;
    buttonReading = 0;
    settle();
    advance(START_BUTTON_DEBOUNCE_US);
    assert(readGameState() == WELCOME); // A hand does not start the game.
    buttonReading = 1;
    settle();
    advance(START_BUTTON_DEBOUNCE_US - 1);
    assert(readGameState() == WELCOME);
    advance(1);
    assert(readGameState() == PLAYING);
    assert(readGameStatus()->airLevel == AIR_AT_START);
    assert(airLEDCount == AIR_AT_START / AIR_PER_LED && motorPower == 0);
    roundStart = testTime;
}

static void moveLever(uint32_t raw)
{
    leverReading = raw;
    advance(SENSOR_CHECK_INTERVAL_US);
}

static void pump(void)
{
    moveLever(0);
    moveLever(PUMP_HIGH_ADC);
    moveLever(0);
}

static void command(char c)
{
    UART_DR = c;
    UART_SR = 0x20 | (txReady ? 0x80 : 0);
    iteration();
    settle();
}

static void runFor(uint32_t duration)
{
    while(duration != 0)
    {
        uint32_t step = duration < SENSOR_CHECK_INTERVAL_US ? duration : SENSOR_CHECK_INTERVAL_US;
        advance(step);
        duration -= step;
    }
}

static void enterHolding(void)
{
    assert(readCycleState() == REPOSITIONING);
    ballReading = readTargetCurrent()->distance;
    uint32_t elapsed = testTime - readTargetCurrent()->repositionStartTime;
    runFor(TARGET_REPOSITION_US - elapsed - 1);
    assert(readCycleState() == REPOSITIONING);
    advance(1);
    assert(readCycleState() == HOLDING);
    for(uint32_t i=0;i<3;i++) assert(targetOutputs[i]==(i+1==(uint32_t)readTargetCurrent()->activeLED));
    assert(readTargetCurrent()->holdingStartTime == readTargetCurrent()->repositionStartTime + TARGET_REPOSITION_US);
}

static void checkGameHoming(void)
{
    reset(0);
    startReading = 0;
    settle();
    uint32_t requests = homeRequests;
    queEvent(START_BUTTON_PRESSED, 0); settle();
    assert(readGameState() == HOMING && homeRequests == requests + 1);
    command('x');
    assert(readGameState() == WELCOME && readGameStatus()->result == STOPPED);
    advance(100000);
    assert(homeRequests == requests + 1);

    queEvent(START_BUTTON_PRESSED, 0); settle();
    assert(readGameState() == HOMING);
    startReading = 1; settle();
    assert(readGameState() == WELCOME && motorPower == 0);
    simulateGameStart(0);
    startReading = 0; settle();
    const enum TargetLED order[] = {targetLED_2, targetLED_1, targetLED_3};
    for(uint32_t i = 0; i < TARGET_ROUND_COUNT; i++)
    {
        assert(readTargetCurrent()->activeLED == order[i]);
        enterHolding();
        runFor(TARGET_HOLD_US - 1);
        if(i == TARGET_ROUND_COUNT - 1) endReading = 1;
        advance(1);
    }
    assert(testTime - roundStart == GAME_DURATION_US);
    assert(readGameState() == HOMING && readGameStatus()->result == WON);
    endReading = 0; settle();
    startReading = 1; settle();
    assert(readGameState() == WELCOME && readGameStatus()->result == WON);

    // A motor fault during the return must preserve the final score.
    reset(0); simulateGameStart(0); startReading = 0; ballReading = 0;
    runFor(GAME_DURATION_US);
    assert(readGameState() == HOMING && readGameStatus()->result == LOST);
    queEvent(MOTOR_FAULT, 0); settle();
    assert(readGameState() == WELCOME && readGameStatus()->result == LOST);
    assert(readGameStatus()->motorFault);
}

static void checkCaptureScores(void)
{
    const enum TargetLED order[] = {targetLED_2, targetLED_1, targetLED_3};
    for(uint32_t mask = 0; mask < (1U << TARGET_ROUND_COUNT); mask++)
    {
        reset(UINT32_MAX - 200000U); simulateGameStart(0);
        uint32_t captured = 0;
        for(uint32_t i = 0; i < TARGET_ROUND_COUNT; i++)
        {
            assert(readTargetCurrent()->activeLED == order[i]);
            ballReading = 0;
            runFor(TARGET_REPOSITION_US);
            assert(readCycleState() == HOLDING);
            if(mask & (1U << i))
            {
                // Enter after holding starts; at least 80% remains.
                ballReading = readTargetCurrent()->distance;
                captured++;
            }
            if(i == 0) { endReading = 1; settle(); }
            runFor(TARGET_HOLD_US - 1);
            assert(readGameStatus()->result == IN_PROGRESS);
            advance(1);
            assert(readTargetCurrent()->roundsPassed == captured);
        }
        assert(testTime - roundStart == GAME_DURATION_US);
        assert(readGameStatus()->result == (captured >= CAPTURES_TO_WIN ? WON : LOST));
    }
    puts("PASS: every capture/miss sequence, exact final deadline, late entry and early arm END.");
}

static void checkFanStatus(void)
{
    reset(0); handReading = 40; runFor(500000);
    assert(strstr(output, "Hand: 40 cm") && strstr(output, "Ball: 40.0 cm"));
    simulateGameStart(40); ballReading = 57; runFor(500000);
    assert(strstr(output, "Hand: 40 cm | Ball request: 40.0 cm | Fan request: "));
    assert(readFanTargetRPM() > 3950); // Ball is below the middle command at startup.
    assert(readGameStatus()->requestedBallMm == 400 && fanCommand > 0);
    queEvent(FAN_RPM_READY, 3500); settle(); runFor(500000);
    assert(readFanTargetRPM() > 3500);
    handReading = 0; runFor(500000);
    assert(strstr(output, "Hand: out of range | Ball request: off | Fan request: 0 RPM") && fanCommand == 0);
    puts("PASS: cm status in both states, valid hand drives fan, hand removal stops it.");
}

int main(int argc, char **argv)
{
    assert(mmap((void *)0x40004000, 0x2000, PROT_READ | PROT_WRITE,
                MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED, -1, 0) != MAP_FAILED);
    checkGameHoming();
    checkCaptureScores();
    checkFanStatus();
    if(argc == 2 && strcmp(argv[1], "--clock-arm") == 0) return 0;
    reset(0);
    // Stable hand input never starts a game. Button bounce restarts its timer.
    handReading = 45; advance(200000);
    assert(readGameState() == WELCOME);
    buttonReading = 1; settle(); advance(START_BUTTON_DEBOUNCE_US / 2);
    buttonReading = 0; settle(); advance(START_BUTTON_DEBOUNCE_US / 2);
    buttonReading = 1; settle(); advance(START_BUTTON_DEBOUNCE_US - 1);
    assert(readGameState() == WELCOME);
    advance(1);
    assert(readGameState() == PLAYING);
    uint32_t readsAtStart = buttonReadCount;
    buttonReading = 0; advance(10000);
    buttonReading = 1; advance(10000);
    assert(buttonReadCount == readsAtStart); // No input reads, not just ignored events.
    queEvent(START_BUTTON_PRESSED, 0); settle();
    assert(readGameState() == PLAYING && readTargetCurrent()->roundNumber == 1);
    command('x');
    advance(START_BUTTON_DEBOUNCE_US * 2);
    assert(readGameState() == WELCOME); // Button held across game-over cannot restart.
    buttonReading = 0; settle(); advance(START_BUTTON_DEBOUNCE_US / 2);
    buttonReading = 1; settle(); advance(START_BUTTON_DEBOUNCE_US * 2);
    assert(readGameState() == WELCOME); // Short release bounce does not rearm.
    buttonReading = 0; settle(); advance(START_BUTTON_DEBOUNCE_US);
    handReading = 0;
    buttonReading = 1; settle(); advance(START_BUTTON_DEBOUNCE_US);
    assert(readGameState() == PLAYING && fanCommand == 0);
    runFor(100000); assert(readGameStatus()->airLevel == AIR_AT_START);
    handReading = 37; runFor(150000); assert(fanCommand > 0);
    handReading = 0; runFor(20000); assert(fanCommand == 0);
    puts("PASS: button debounce, no hand auto-start, no reads during play, held-button and release-bounce rejection.");

    // Held at power-up: require release and a fresh press, also across time wrap.
    reset(UINT32_MAX - 1000U);
    buttonReading = 1; settle(); advance(START_BUTTON_DEBOUNCE_US * 2);
    assert(readGameState() == WELCOME);
    simulateGameStart(70);
    assert(readGameState() == PLAYING);
    puts("PASS: button held at startup, Timer 2 wrap and explicit release before starting.");

    // Repositioning still uses the full period: an early visit cannot pass.
    reset(0);
    handReading = 45; advance(10000);
    handReading = 0; advance(START_BUTTON_DEBOUNCE_US);
    assert(readGameState() == WELCOME);
    simulateGameStart(70);
    ballReading = readTargetCurrent()->distance;
    runFor(TARGET_REPOSITION_US - SENSOR_CHECK_INTERVAL_US);
    assert(readCycleState() == REPOSITIONING);
    ballReading = 0;
    advance(SENSOR_CHECK_INTERVAL_US);
    assert(readGameState() == PLAYING && readCycleState() == HOLDING);
    runFor(TARGET_HOLD_US);
    assert(readTargetCurrent()->roundNumber == 2 && readTargetCurrent()->roundsPassed == 0);

    reset(0); simulateGameStart(45); enterHolding();
    ballReading = 0; advance(SENSOR_CHECK_INTERVAL_US);
    runFor(TARGET_HOLD_US - SENSOR_CHECK_INTERVAL_US - 1);
    assert(readCycleState() == HOLDING);
    advance(1);
    assert(readGameState() == PLAYING && readTargetCurrent()->roundNumber == 2 && readTargetCurrent()->roundsPassed == 0);
    puts("PASS: holding uses its entire period and insufficient in-range time fails.");

    // Exactly 80% in two visits must pass through the real event/framework path.
    reset(0); simulateGameStart(45); enterHolding();
    uint32_t goodPart = TARGET_REQUIRED_TIME_US / 2;
    uint32_t badPart = (TARGET_HOLD_US - TARGET_REQUIRED_TIME_US) / 2;
    runFor(goodPart);
    ballReading = 0; queEvent(BALL_SAMPLE_READY, 0); settle();
    runFor(badPart);
    ballReading = readTargetCurrent()->distance; queEvent(BALL_SAMPLE_READY, readTargetCurrent()->activeLED); settle();
    runFor(TARGET_REQUIRED_TIME_US - goodPart);
    ballReading = 0; queEvent(BALL_SAMPLE_READY, 0); settle();
    runFor(TARGET_HOLD_US - TARGET_REQUIRED_TIME_US - badPart);
    assert(readTargetCurrent()->roundsPassed == 1 && readGameState() == PLAYING);
    assert(readCycleState() == REPOSITIONING);
    puts("PASS: two separate in-range visits totaling exactly 80% advance to the next round.");

    // Complete all configured rounds with continuous fresh samples, including timer wrap.
    reset(UINT32_MAX - 200000U); simulateGameStart(70);
    enum TargetLED previousTarget = targetLED_OFF;
    for(uint32_t round = 1; round <= TARGET_ROUND_COUNT; round++)
    {
        assert(readTargetCurrent()->roundNumber == round);
        assert(readTargetCurrent()->activeLED >= targetLED_1 && readTargetCurrent()->activeLED <= targetLED_3);
        assert(readTargetCurrent()->activeLED != previousTarget);
        previousTarget = readTargetCurrent()->activeLED;
        enterHolding();
        runFor(TARGET_HOLD_US - 1);
        assert(readCycleState() == HOLDING);
        advance(1);
        assert(readTargetCurrent()->roundsPassed == round);
        if(round != TARGET_ROUND_COUNT) assert(readCycleState() == REPOSITIONING);
    }
    assert(readGameState() == WELCOME && readGameStatus()->result == WON);
    assert(readTargetCurrent()->activeLED == targetLED_OFF && fanCommand == 0);
    for(uint32_t i=0;i<3;i++) assert(targetOutputs[i]==0);
    puts("PASS: all configured rounds, no consecutive target repeats, full holding periods, win and Timer 2 wraparound.");

    // Pump edges and configurable reward: mid-stroke or a held maximum cannot count.
    reset(0); simulateGameStart(70);
    updateFanFromHand(70, 100);
    runFor((uint32_t)(30U * AIR_BUDGET_PER_PERCENT / FAN_DUTY_SCALE));
    setFanTargetRPM(0);
    assert(readGameStatus()->airLevel == 70);
    moveLever(PUMP_LOW_ADC + 1); moveLever(PUMP_HIGH_ADC - 1); moveLever(PUMP_LOW_ADC);
    assert(readGameStatus()->pumpCount == 0);
    moveLever(PUMP_HIGH_ADC); moveLever(PUMP_HIGH_ADC); moveLever(PUMP_HIGH_ADC - 1);
    moveLever(PUMP_HIGH_ADC); moveLever(PUMP_LOW_ADC + 1);
    assert(readGameStatus()->pumpCount == 0);
    moveLever(PUMP_LOW_ADC);
    uint32_t airAfterStroke = PUMPS_PER_AIR_LED == 1 ? 80 : 70;
    assert(readGameStatus()->airLevel == airAfterStroke);
    assert(readGameStatus()->pumpCount == 1U % PUMPS_PER_AIR_LED);
    for(uint32_t i = 0; i < 5; i++) moveLever(0);
    assert(readGameStatus()->airLevel == airAfterStroke);
    assert(readGameStatus()->pumpCount == 1U % PUMPS_PER_AIR_LED);
    for(uint32_t i = 1; i < PUMPS_PER_AIR_LED; i++) pump();
    assert(readGameStatus()->pumpCount == 0 && readGameStatus()->airLevel == 80 && fanCommand == 0);
    for(uint32_t i = 0; i < 4 * PUMPS_PER_AIR_LED; i++) queEvent(PUMP_COMPLETE, 0);
    settle();
    assert(readGameStatus()->airLevel == 100);
    puts("PASS: min-max-min pumping, no duplicate/partial strokes, configurable pump reward and air cap.");

    // Use the actual fan driver at full duty. One percent left still allows full PWM.
    reset(UINT32_MAX - 10000U); simulateGameStart(0);
    updateFanFromHand(70, 100);
    uint32_t fullSpeedTime = (uint32_t)(AIR_FULL_BUDGET / FAN_DUTY_SCALE);
    runFor(fullSpeedTime - 10000U);
    assert(readGameStatus()->airLevel == 1 && airLEDCount == 1 && fanCommand == 1000);
    runFor(10000U);
    assert(readGameStatus()->airLevel == 0 && airLEDCount == 0 && fanCommand == 0);
    handReading = 37;
    runFor(150000);
    assert(fanCommand == 0);
    for(uint32_t i = 0; i < PUMPS_PER_AIR_LED; i++) pump();
    runFor(20000);
    assert(readGameStatus()->airLevel == 10 && airLEDCount == 1 && fanCommand > 100);
    assert(readTargetCurrent()->repositionStartTime == roundStart);
    puts("PASS: full PWM at 1%, zero drive on empty, automatic restart on refill.");

    reset(0); simulateGameStart(45);
    endReading = 1; settle();
    assert(readGameState() == PLAYING && readGameStatus()->result == IN_PROGRESS);
    command('h'); assert(readGameState() == PLAYING);
    endReading = 0; settle();
    command('p'); assert(readGameStatus()->pumpCount == 1U % PUMPS_PER_AIR_LED);
    command('x'); assert(readGameState() == WELCOME && readGameStatus()->result == STOPPED);
    simulateGameStart(45); command('t'); assert(readGameState() == PLAYING);
    puts("PASS: physical END interlock and serial start, pump, stop and timeout events.");

    reset(0); simulateGameStart(45); txReady = 0; UART_SR = 0;
    ballReading = 0; runFor(GAME_DURATION_US);
    assert(readGameState() == WELCOME && readGameStatus()->result == LOST && fanCommand == 0);
    assert(motorPower == 0 && airLEDCount == 0);
    txReady = 1; settle();
    reset(0); simulateGameStart(45);
    for(uint32_t i = 0; i < EVENT_QUEUE_SIZE; i++) assert(queEvent(PUMP_COMPLETE, 0));
    assert(queEvent(PUMP_COMPLETE, 0) == 0); sendEvent();
    assert(readGameState() == WELCOME && fanCommand == 0 && readGameStatus()->queueErrors == 1);
    puts("PASS: UART backpressure cannot block deadlines; event queue overflow stops play.");
}
