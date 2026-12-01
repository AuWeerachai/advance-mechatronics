#define _GNU_SOURCE
#include "config_sensor.h"
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <sys/mman.h>
#include "game_config.h"
#include "stm32f446xx_dma_controller_mort.h"

#define main firmware_main
#include "../src/main.c"
#undef main

#define REG(a) (*(volatile uint32_t *)(uintptr_t)(a))
static uint32_t now, fanDuty, motorHome, motorEnd;
static volatile uint16_t * adc;

// Simulate peripheral inputs/time; use the real sensors, calibration and game code.
void initSpeaker(void) {}
void playTone(uint32_t frequency) { (void)frequency; }
void stopSpeaker(void) {}
void initMotorEncoder(void) {}
void startClockArm(uint32_t now) { (void)now; writeMotorPower(0); }
void homeClockArm(uint32_t now) { (void)now; writeMotorPower(0); }
void stopClockArm(void) { writeMotorPower(0); }
uint32_t updateClockArm(uint32_t now) { (void)now; return 1; }
void initTimer2(void) {}
uint32_t readTimer2(void) { return now; }
void initUSART3(void) {}
void initFan(void) { fanDuty = 0; }
void writeFanDuty(uint32_t duty) { assert(duty <= 1000); fanDuty = duty; }
static uint32_t airLEDCount;
static int32_t motorPower;
static uint32_t targetOutputs[3];
void initTargetLEDs(void) { for(uint32_t i=0;i<3;i++) targetOutputs[i]=0; }
void writeTargetLED(uint32_t number, uint32_t value) { assert(number>=1 && number<=3); targetOutputs[number-1]=value; }
void initAirLEDs(void) { airLEDCount = 0; }
void writeAirLEDs(uint32_t count) { assert(count <= 10); airLEDCount = count; }
void initMotor(void) { motorPower = 0; }
void writeMotorPower(int32_t power) { motorPower = power; }
void initGpioA3AsAnalog(void) {}
void initStartButtonPin(void) {}
uint32_t startButtonPinPressed(void) { return 0; }
void initGpioF4AsAnalog(void) {}
void initGpioF5AsAnalog(void) {}
void initGpioC9AsInput(void) {}
void initGpioC8AsInput(void) {}
uint32_t readGpioC8(void) { return motorHome; }
uint32_t readGpioC9(void) { return motorEnd; }
void initDMA2Stream0(volatile uint16_t * destination, uint32_t count)
{
    assert(count == 3); adc = destination;
}
void initADC3(void) {}
void startADC3(void) {}

static void settle(void)
{
    for(uint32_t i = 0; i < 64; i++)
    {
        REG(0x40004800) = 0x80;
        checkEvents();
        sendEvent();
        serviceSerialOutput();
    }
}

static void advance(uint32_t duration)
{
    while(duration > 0)
    {
        uint32_t step = duration < 1000 ? duration : 1000;
        now += step;
        duration -= step;
        settle();
    }
}

static uint16_t rawAt(uint32_t cm)
{
    if(cm==TARGET_LED_1_DISTANCE_CM) return BALL_TOP_ADC;
    if(cm==TARGET_LED_2_DISTANCE_CM) return BALL_MIDDLE_ADC;
    if(cm==TARGET_LED_3_DISTANCE_CM) return BALL_BOTTOM_ADC;
    assert(0); return 0;
}

static void resetGameAt(uint32_t startTime)
{
    now = startTime; motorHome = 1; motorEnd = 0;
    REG(0x40004800) = 0x80;
    initProject();
    adc[0] = SHARP_ADC_30_CM;
    adc[1] = SHARP_ADC_45_CM;
    adc[2] = 0;
    settle();
    advance(100000);
    queEvent(START_BUTTON_PRESSED, 0); settle();
    assert(readGameState() == PLAYING);
    adc[0] = rawAt(readTargetCurrent()->distance);
}

static void resetGame(void)
{
    resetGameAt(0);
}

static void enterHolding(void)
{
    uint32_t elapsed = now - readTargetCurrent()->repositionStartTime;
    advance(TARGET_REPOSITION_US - elapsed);
    assert(readCycleState() == HOLDING);
}

int main(void)
{
    assert(mmap((void *)0x40004000, 0x2000, PROT_READ | PROT_WRITE,
                MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED, -1, 0) != MAP_FAILED);
    resetGame();
    uint32_t goodDuty = fanDuty;
    adc[1] = 0; advance(10000);
    uint32_t badDuty = fanDuty;
    adc[1] = SHARP_ADC_45_CM; advance(10000);
    printf("HAND_DROPOUT: normal=%u, one bad sample=%u, recovered=%u (duty /1000)\n", goodDuty, badDuty, fanDuty);
    assert(goodDuty == 875 && badDuty == 0 && fanDuty == 875);

    resetGame();
    advance(TARGET_REPOSITION_US - 10000);
    adc[0] = 4095; advance(10000);
    assert(readCycleState() == HOLDING && readTargetCurrent()->timeInRange == 0);
    puts("BALL_DEADLINE_GLITCH: holding starts with no credit for the out-of-range sample.");

    resetGame(); advance(TARGET_REPOSITION_US - (BALL_ADC_FILTER_SAMPLES + BALL_TARGET_CONFIRM_SAMPLES) * SENSOR_CHECK_INTERVAL_US);
    adc[0]=4095; advance((BALL_ADC_FILTER_SAMPLES + BALL_TARGET_CONFIRM_SAMPLES) * SENSOR_CHECK_INTERVAL_US);
    assert(readCycleState() == HOLDING && readTargetCurrent()->timeInRange == 0);
    puts("BALL_DEADLINE_OUTSIDE: holding starts outside the target.");

    resetGame(); adc[0]=0; advance(TARGET_REPOSITION_US - 10000);
    adc[0]=rawAt(readTargetCurrent()->distance); advance(10000);
    assert(readCycleState() == HOLDING && readTargetCurrent()->timeInRange == 0);
    puts("BALL_DEADLINE_ENTRY: a single inside reading at the deadline is not confirmed.");

    resetGame(); enterHolding();
    uint16_t goodBall = adc[0];
    uint32_t holdStart = readTargetCurrent()->holdingStartTime;
    for(uint32_t i = 0; i < TARGET_HOLD_US / 10000; i++)
    {
        adc[0] = i % 10 == 0 ? 4095 : goodBall;
        advance(10000);
    }
    assert(readTargetCurrent()->roundsPassed == 1);
    printf("HOLD_10_PERCENT_DROPOUT: passed after %u ms; isolated invalid samples receive no time credit.\n", (now - holdStart) / 1000);

    resetGame();
    adc[1] = SHARP_ADC_MIN; advance(10000);
    uint32_t edgeDuty = fanDuty;
    adc[1] = SHARP_ADC_MIN - 1; advance(10000);
    printf("HAND_RANGE_EDGE: ADC %u -> %u duty; ADC %u -> %u duty.\n", SHARP_ADC_MIN, edgeDuty, SHARP_ADC_MIN - 1, fanDuty);
    assert(edgeDuty == 1000 && fanDuty == 0);

    // Exact percentage checks using real raw ADC values through the whole game.
    const uint32_t dropoutPercent[] = {0, 10, 20, 21, 30, 100};
    for(uint32_t test = 0; test < 6; test++)
    {
        resetGame(); enterHolding();
        goodBall = adc[0];
        uint32_t badPercent = dropoutPercent[test];
        uint32_t selectedTarget = readTargetCurrent()->activeLED;
        uint32_t expectedGoodTime = 0;
        for(uint32_t i = 0; i < TARGET_HOLD_US / 10000; i++)
        {
            adc[0] = i % 100 < badPercent ? 0 : goodBall;
            if(readBallTarget()==selectedTarget) expectedGoodTime += 10000;
            advance(10000);
        }
        uint32_t passed = readTargetCurrent()->roundsPassed != 0;
        assert(passed == (expectedGoodTime >= TARGET_REQUIRED_TIME_US));
        printf("HOLD_DROPOUT_%u_PERCENT: %s, confirmed holding time %u ms\n",
               badPercent, passed ? "PASS ROUND" : "FAIL ROUND", expectedGoodTime / 1000);
    }

    // A raw value can be wrong while still lying inside the accepted ADC range.
    resetGame();
    adc[1] = SHARP_ADC_70_CM; advance(10000);
    printf("HAND_VALID_RANGE_SPIKE: one sample at 70 cm commands %u duty.\n", fanDuty);
    assert(fanDuty == 1000);

    // Noise near the raw acceptance boundary can repeatedly switch the command.
    resetGame();
    uint32_t changes = 0, lastDuty = fanDuty;
    for(uint32_t i = 0; i < 20; i++)
    {
        adc[1] = i % 2 == 0 ? SHARP_ADC_MIN : SHARP_ADC_MIN - 1;
        advance(10000);
        if(fanDuty != lastDuty) changes++;
        lastDuty = fanDuty;
    }
    printf("HAND_RANGE_EDGE_CHATTER: %u PWM changes in 200 ms.\n", changes);

    // Each target at its calibration point, with +/-15 raw counts of noise.
    resetGame();
    const int32_t noise[] = {0, 15, -15, 7, -7, 2, -2};
    uint32_t noiseIndex = 0;
    while(readGameState() == PLAYING)
    {
        adc[0] = (uint16_t)(rawAt(readTargetCurrent()->distance) + noise[noiseIndex % 7]);
        adc[1] = (uint16_t)(SHARP_ADC_45_CM + noise[noiseIndex % 7]);
        noiseIndex++;
        advance(10000);
        assert(now <= GAME_DURATION_US + 100000U);
    }
    assert(readGameStatus()->result == WON);
    puts("SMALL_RAW_NOISE: all rounds pass with +/-15 raw ADC counts around the configured calibration points.");

    // Software cannot distinguish a stuck valid value from a stationary ball.
    resetGame(); enterHolding(); advance(TARGET_HOLD_US);
    assert(readTargetCurrent()->roundsPassed == 1);
    puts("STUCK_VALID_VALUE: still accepted as stationary; no freshness diagnostic exists for the sensor/DMA path.");

    // Simulate a scheduling gap spanning the deadline, then a late arrival.
    resetGame(); adc[0] = 0; advance(TARGET_REPOSITION_US - 20000);
    now += 100000; // No event checks during the simulated stall.
    adc[0] = rawAt(readTargetCurrent()->distance); settle();
    printf("LATE_DEADLINE_CHECK: checked 80 ms late; holding_started=%u.\n", readCycleState() == HOLDING);
    assert(readGameState() == PLAYING && readTargetCurrent()->timeInRange == 0);

    const uint32_t lateness[] = {0, BALL_SAMPLE_MAX_GAP_US, BALL_SAMPLE_MAX_GAP_US + 1, 80000};
    for(uint32_t wrap = 0; wrap < 2; wrap++)
    {
        for(uint32_t i = 0; i < 4; i++)
        {
            resetGameAt(wrap ? UINT32_MAX - 2000000U : 0);
            advance(TARGET_REPOSITION_US - 10000);
            now += 10000 + lateness[i]; settle();
            assert(readCycleState() == HOLDING);
            if(lateness[i] + 10000 > BALL_SAMPLE_MAX_GAP_US)
                assert(readGameState() == PLAYING && readTargetCurrent()->timeInRange == 0);
        }
    }
    puts("DEADLINE_DELAY_LIMIT: sampling gaps above 20 ms require fresh confirmation, including timer wrap.");

    const uint32_t calibrationRaw[] = {SHARP_ADC_20_CM, SHARP_ADC_30_CM, SHARP_ADC_40_CM,
        SHARP_ADC_45_CM, SHARP_ADC_50_CM, SHARP_ADC_55_CM, SHARP_ADC_60_CM, SHARP_ADC_65_CM, SHARP_ADC_70_CM};
    const uint32_t calibrationCm[] = {20, 30, 40, 45, 50, 55, 60, 65, 70};
    puts("CALIBRATION_NOISE_SWEEP: +/-15 ADC counts, all integer readings equally represented.");
    for(uint32_t i = 0; i < 9; i++)
    {
        uint32_t minimum = 100, maximum = 0, invalid = 0;
        for(int32_t error = -15; error <= 15; error++)
        {
            uint32_t distance = calculateSharpDistanceCm((uint32_t)((int32_t)calibrationRaw[i] + error));
            if(distance == 0) invalid++;
            else
            {
                if(distance < minimum) minimum = distance;
                if(distance > maximum) maximum = distance;
            }
        }
        printf("  %u cm: valid output %u..%u cm; %u/31 invalid values.\n", calibrationCm[i], minimum, maximum, invalid);
    }
    printf("TOO_CLOSE_AMBIGUITY: the previously observed near-sensor raw value 1398 maps to %u cm.\n", calculateSharpDistanceCm(1398));

    resetGame();
    uint32_t airBeforeStroke = readGameStatus()->airLevel;
    adc[2] = 0; advance(10000);
    adc[2] = 4095; advance(10000);
    adc[2] = 0; advance(10000);
    assert(readGameStatus()->pumpCount == 1U % PUMPS_PER_AIR_LED);
    assert(readGameStatus()->airLevel >= airBeforeStroke - 1U);
    puts("LEVER_SPIKE: one full-scale spike followed by low counts as a stroke.");

    resetGame();
    motorEnd = 1; settle(); motorEnd = 0; settle();
    assert(readGameStatus()->result == IN_PROGRESS);
    puts("MOTOR_END_GLITCH: an END edge stops only the arm.");
}
