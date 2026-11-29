#include "config_sensor.h"
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include "../src/game_stateMachine.c"
#include "game_config.h"

static uint32_t handReading, leverReading;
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
    struct Event event = {REPOSITION_TIMEOUT, target.distance, start + TARGET_REPOSITION_US};
    runCycleStateMachine(event);
    assert(readCycleState() == HOLDING);
    assert(scheduledEvent == HOLDING_TIMEOUT && scheduledStart == event.time);
    assert(scheduledDuration == TARGET_HOLD_US);
}

static uint32_t holdingPassed(void)
{
    capturedEvent = NO_EVENT;
    struct Event event = {HOLDING_TIMEOUT, target.distance, target.holdingStartTime + TARGET_HOLD_US};
    runCycleStateMachine(event);
    assert(capturedEvent == ROUND_PASSED || capturedEvent == ROUND_FAILED);
    return capturedEvent == ROUND_PASSED;
}

// Spread in-range time across two separate visits, using timed sensor samples.
static void holdFor(uint32_t goodTime)
{
    uint32_t start = readTargetCurrent()->holdingStartTime;
    uint32_t distance = readTargetCurrent()->distance;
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
    uint32_t d = readTargetCurrent()->distance;
    assert(checkBallAtTarget(d) && checkBallAtTarget(d - 3) && checkBallAtTarget(d + 3));
    assert(!checkBallAtTarget(d - 4) && !checkBallAtTarget(d + 4) && !checkBallAtTarget(0));
    holdFor(TARGET_REQUIRED_TIME_US);
    assert(readTargetCurrent()->timeInRange == TARGET_REQUIRED_TIME_US);
    assert(holdingPassed());
    prepare(UINT32_MAX - TARGET_REPOSITION_US - 50000U);
    holdFor(TARGET_REQUIRED_TIME_US - 1);
    assert(readTargetCurrent()->timeInRange == TARGET_REQUIRED_TIME_US - 1);
    assert(!holdingPassed());
    puts("PASS: inclusive +/-3 cm, cumulative exact 80% passes, one microsecond below fails, counter wrap.");

    prepare(0);
    accumulateHoldingTime(readTargetCurrent()->distance, TARGET_REPOSITION_US + TARGET_HOLD_US);
    assert(readTargetCurrent()->timeInRange == 0 && !holdingPassed());
    prepare(0);
    holdFor(TARGET_HOLD_US);
    assert(readTargetCurrent()->timeInRange == TARGET_HOLD_US);
    accumulateHoldingTime(readTargetCurrent()->distance, TARGET_REPOSITION_US + TARGET_HOLD_US + 10000);
    assert(readTargetCurrent()->timeInRange == TARGET_HOLD_US);
    target.activeLED = targetLED_OFF; assert(!checkBallAtTarget(d));
    puts("PASS: missing samples earn no hold time, credited time stops at the deadline, inactive targets cannot match.");
    const uint32_t distances[] = {0, TARGET_LED_1_DISTANCE_CM,
                                  TARGET_LED_2_DISTANCE_CM, TARGET_LED_3_DISTANCE_CM};
    uint32_t firstSeen[4] = {0};
    uint32_t nextSeen[4][4] = {{0}};
    handReading = 0; leverReading = 0;
    for(uint32_t firstTime = 0; firstTime < 3; firstTime++)
    {
        // Every new game can select any LED, even after another game was active.
        resetCycle();
        startCycle(firstTime);
        enum TargetLED first = readTargetCurrent()->activeLED;
        assert(first >= targetLED_1 && first <= targetLED_3);
        firstSeen[first] = 1;
        assert(readTargetCurrent()->roundNumber == 1 && readTargetCurrent()->roundsPassed == 0);
        assert(readTargetCurrent()->distance == distances[first]);

        // Try different input/timer values from each possible current LED.
        for(uint32_t value = 0; value < 16; value++)
        {
            handReading = 0; leverReading = 0;
            resetCycle();
            startCycle(firstTime);
            handReading = value;
            startCycle(UINT32_MAX - value / 2);
            enum TargetLED next = readTargetCurrent()->activeLED;
            assert(next >= targetLED_1 && next <= targetLED_3 && next != first);
            assert(readTargetCurrent()->distance == distances[next]);
            nextSeen[first][next] = 1;
        }
        handReading = 0; leverReading = 0;
    }
    for(uint32_t current = 1; current <= 3; current++)
    {
        assert(firstSeen[current]);
        for(uint32_t next = 1; next <= 3; next++)
            assert(nextSeen[current][next] == (current != next));
    }

    // Unchanged inputs must still give a different target without a retry loop.
    for(uint32_t i = 0; i < 100; i++)
    {
        enum TargetLED previous = readTargetCurrent()->activeLED;
        startCycle(0);
        assert(readTargetCurrent()->activeLED != previous);
    }
    puts("PASS: any first target, both alternatives from every LED, no consecutive repeats and correct target distance.");
}
