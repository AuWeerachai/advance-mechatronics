#include "config_sensor.h"
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include "../src/game_stateMachine.c"
#include "game_config.h"

static uint32_t handReading, leverReading;
void resetBallFilter(void) {}
void showTarget(uint32_t number) { assert(number<=3); }
static enum EventType capturedEvent, scheduledEvent;
static uint32_t scheduledStart, scheduledDuration;

uint32_t queEvent(enum EventType type, uint32_t value)
{
    (void)value;
    capturedEvent = type;
    return 1;
}

void startRoundTimer(enum EventType type, uint32_t start, uint32_t duration)
{
    scheduledEvent = type;
    scheduledStart = start;
    scheduledDuration = duration;
}
uint32_t readHandSensor(void) { return handReading; }
uint32_t readLeverSensor(void) { return leverReading; }

static void prepare(uint32_t start)
{
    resetCycle();
    gameState = PLAYING;
    startCycle(start);
    assert(readCycleState() == REPOSITIONING);
    assert(scheduledEvent == REPOSITION_TIMEOUT && scheduledStart == start);
    assert(scheduledDuration == TARGET_REPOSITION_US);
    struct Event event = {REPOSITION_TIMEOUT, target.activeLED, start + TARGET_REPOSITION_US};
    runCycleStateMachine(event);
    assert(readCycleState() == HOLDING);
    assert(scheduledEvent == HOLDING_TIMEOUT && scheduledStart == event.time);
    assert(scheduledDuration == TARGET_HOLD_US);
}

static uint32_t holdingPassed(void)
{
    capturedEvent = NO_EVENT;
    struct Event event = {HOLDING_TIMEOUT, target.activeLED, target.holdingStartTime + TARGET_HOLD_US};
    runCycleStateMachine(event);
    assert(capturedEvent == ROUND_PASSED || capturedEvent == ROUND_FAILED);
    return capturedEvent == ROUND_PASSED;
}

// Spread in-range time across two separate visits, using timed sensor samples.
static void holdFor(uint32_t goodTime)
{
    uint32_t start = readTargetCurrent()->holdingStartTime;
    uint32_t distance = readTargetCurrent()->activeLED;
    uint32_t firstGood = goodTime / 2;
    uint32_t firstBad = (TARGET_HOLD_US - goodTime) / 2;
    for(uint32_t elapsed = 0; elapsed < TARGET_HOLD_US;)
    {
        uint32_t step = SENSOR_CHECK_INTERVAL_US;
        uint32_t reading = elapsed < firstGood ||
            (elapsed >= firstGood + firstBad && elapsed < goodTime + firstBad) ? distance : 0;
        // Stop the interval precisely at every transition and at the window end.
        uint32_t limits[] = {firstGood, firstGood + firstBad, goodTime + firstBad, TARGET_HOLD_US};
        for(unsigned int i = 0; i < 4; i++)
            if(limits[i] > elapsed && limits[i] - elapsed < step) step = limits[i] - elapsed;
        accumulateHoldingTime(reading, start + elapsed);
        elapsed += step;
        accumulateHoldingTime(reading, start + elapsed);
    }
}

int main(void)
{
    prepare(0);
    uint32_t d = readTargetCurrent()->activeLED;
    for(uint32_t i=0;i<=3;i++) assert(checkBallAtTarget(i)==(i==d));
    holdFor(TARGET_REQUIRED_TIME_US);
    assert(readTargetCurrent()->timeInRange == TARGET_REQUIRED_TIME_US);
    assert(holdingPassed());
    prepare(UINT32_MAX - TARGET_REPOSITION_US - 50000U);
    holdFor(TARGET_REQUIRED_TIME_US - 1);
    assert(readTargetCurrent()->timeInRange == TARGET_REQUIRED_TIME_US - 1);
    assert(!holdingPassed());
    puts("PASS: selected filtered target only, cumulative exact 80% passes, one microsecond below fails, counter wrap.");

    prepare(0);
    accumulateHoldingTime(readTargetCurrent()->activeLED, TARGET_REPOSITION_US + TARGET_HOLD_US);
    assert(readTargetCurrent()->timeInRange == 0 && !holdingPassed());
    prepare(0);
    holdFor(TARGET_HOLD_US);
    assert(readTargetCurrent()->timeInRange == TARGET_HOLD_US);
    accumulateHoldingTime(readTargetCurrent()->activeLED, TARGET_REPOSITION_US + TARGET_HOLD_US + 10000);
    assert(readTargetCurrent()->timeInRange == TARGET_HOLD_US);
    target.activeLED = targetLED_OFF; assert(!checkBallAtTarget(d));
    puts("PASS: missing samples earn no hold time, credited time stops at the deadline, inactive targets cannot match.");
    const uint32_t distances[] = {0, TARGET_LED_1_DISTANCE_CM,
                                  TARGET_LED_2_DISTANCE_CM, TARGET_LED_3_DISTANCE_CM};
    const enum TargetLED order[] = {targetLED_2, targetLED_1, targetLED_3};
    for(uint32_t game = 0; game < 2; game++)
    {
        resetCycle();
        for(uint32_t round = 0; round < TARGET_ROUND_COUNT; round++)
        {
            startCycle(round * (TARGET_REPOSITION_US + TARGET_HOLD_US));
            assert(target.roundNumber == round + 1 && target.activeLED == order[round]);
            assert(target.distance == distances[order[round]]);
        }
    }
    puts("PASS: every game starts at middle and follows the configured order.");
}
