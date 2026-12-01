#include <assert.h>
#include <stdio.h>
#define main bench_main
#include "ball_fan_test.c"
#undef main

static uint32_t testTime, testADC = 1280, testBand, commanded;
uint32_t readTimer2(void) { return testTime; }
uint32_t readFilteredBallSensor(void) { return testADC; }
uint32_t readBallTarget(void) { return testBand; }
uint32_t setFanTargetRPM(uint32_t rpm)
{
    assert(rpm == 0 || (rpm >= BALL_TEST_MIN_RPM && rpm <= BALL_TEST_MAX_RPM));
    commanded = rpm;
    return 0;
}
int main(void)
{
    for(uint32_t target = 1; target <= 3; target++)
    {
        testTime = UINT32_MAX - 1000000;
        testBand = target;
        testADC = target == 1 ? BALL_TOP_ADC : target == 2 ? BALL_MIDDLE_ADC : BALL_BOTTOM_ADC;
        startBallHold(target);
        for(unsigned i=0;i<40;i++)
        {
            testTime += BALL_TEST_CONTROL_US;
            updateBallHold(testTime,testADC,testBand);
        }
        assert(holdResult == 2 && commanded == 0);
    }
    testTime=0;testADC=1280;testBand=0;startBallHold(3);
    for(unsigned i=0;i<301;i++)
    {
        testTime += BALL_TEST_CONTROL_US;
        updateBallHold(testTime,1280,0);
    }
    assert(holdResult == 4 && commanded == 0);
    startBallHold(3);testTime+=BALL_TEST_CONTROL_US;
    updateBallHold(testTime,2600,1);assert(holdResult==3 && commanded==0);
    startBallHold(2);testTime+=400000;
    updateBallHold(testTime,2300,2);assert(holdResult==3 && commanded==0);
    startBallHold(0);assert(holdResult==0 && commanded==0);
    puts("PASS: ball hold windows, all targets, timeout, position limits, timing gap, wraparound and stop.");
}
