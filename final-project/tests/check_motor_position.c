#define _GNU_SOURCE
#include <assert.h>
#include "game_config.h"
#include <stdio.h>
#include <sys/mman.h>
#define main positionBenchMain
#include "motor_position_test.c"
#undef main
#include "../hardware-edited/stm32f446xx_interruptcontroller_mort.c"

uint32_t readTimer2(void) { return 0; }

static int32_t appliedPower;
static uint32_t ahbClock, apbClock;
#define REG(a) (*(volatile uint32_t *)(uintptr_t)(a))
void RCC_AHB1PeriphClockCmd(uint32_t bits, FunctionalState_mort s) { assert(s == ENABLE); ahbClock |= bits; }
void RCC_APB2PeriphClockCmd(uint32_t bits, FunctionalState_mort s) { assert(s == ENABLE); apbClock |= bits; }
void writeMotorPower(int32_t power)
{
    appliedPower = power;
    assert(power >= -POSITION_MAX_POWER && power <= POSITION_MAX_POWER);
}

static void resetTest(void)
{
    encoderCount = 0;
    previousPins = 0;
    state = STOPPED;
    originCount = 0;
    travelCounts = 0;
    encoderDirection = 1;
    previousPosition = 0;
    motorPower = 0;
    stoppedPower = 0;
    calibrated = 0;
    elapsedTime = 0;
    appliedPower = 0;
    tuningProfile = 1;
    tuningOutput = 0;
    positionKp = POSITION_KP;
    positionKd = POSITION_KD;
    velocityInterval = POSITION_CONTROL_INTERVAL_US;
    measuredVelocity = 0.0f;
}

static void calibrate(int32_t counts)
{
    handlePositionCommand('c', 0, 1, 0);
    assert(state == CALIBRATING && appliedPower == 0);
    encoderCount = counts;
    runPositionTest(0, 0, 1);
    assert(state == STOPPED && calibrated == 1 && appliedPower == 0);
    assert(travelCounts == (counts < 0 ? -counts : counts));
    encoderCount = 0;
}

static void checkGameArm(void)
{
    uint32_t start = UINT32_MAX - 500000U;
    for(int sign = -1; sign <= 1; sign += 2)
    {
        encoderCount = 0;
        startClockArm(start);
        for(uint32_t t = MOTOR_POSITION_INTERVAL_US; t < GAME_DURATION_US; t += MOTOR_POSITION_INTERVAL_US)
        {
            encoderCount = sign * (int32_t)((uint64_t)t * MOTOR_TRAVEL_COUNTS / GAME_DURATION_US);
            assert(updateClockArm(start + t));
            assert(appliedPower >= 0);
        }
        assert(updateClockArm(start + GAME_DURATION_US) && appliedPower == 0);
        uint32_t finish = start + GAME_DURATION_US;
        homeClockArm(finish);
        assert(updateClockArm(finish + MOTOR_REVERSE_PAUSE_US - 1) && appliedPower == 0);
        uint32_t reverse = finish + MOTOR_REVERSE_PAUSE_US;
        assert(updateClockArm(reverse) && appliedPower == 0);
        assert(updateClockArm(reverse + 100000U) && appliedPower < 0);
        // At 1 second the reverse target is 10.6 counts. It should keep
        // driving from 5 counts, then coast when ahead at 12 counts.
        encoderCount -= 5 * sign;
        assert(updateClockArm(reverse + 990000U));
        assert(updateClockArm(reverse + 1000000U) && appliedPower < 0);
        encoderCount -= 7 * sign;
        assert(updateClockArm(reverse + 1010000U) && appliedPower == 0);
        stopClockArm();
        assert(updateClockArm(reverse + 1100000U) && appliedPower == 0);

        // Homing after reset, with a stalled encoder and no HOME signal.
        homeClockArm(start);
        assert(updateClockArm(start + MOTOR_REVERSE_PAUSE_US));
        assert(updateClockArm(start + MOTOR_REVERSE_PAUSE_US + 100000U) && appliedPower < 0);
        assert(!updateClockArm(start + MOTOR_REVERSE_PAUSE_US + 100000U + MOTOR_STALL_TIMEOUT_US));
        assert(appliedPower == 0);
    }
    puts("PASS: game forward deadline, coast before reverse, reverse duty, HOME stop and encoder stall.");
}

int main(void)
{
    assert(calibrated == 1 && travelCounts == 106 && encoderDirection == 0);
    assert(mmap((void *)0x40020000, 0x2000, PROT_READ | PROT_WRITE,
                MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED, -1, 0) != MAP_FAILED);
    assert(mmap((void *)0x40013000, 0x1000, PROT_READ | PROT_WRITE,
                MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED, -1, 0) != MAP_FAILED);
    assert(mmap((void *)0xE000E000, 0x1000, PROT_READ | PROT_WRITE,
                MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED, -1, 0) != MAP_FAILED);
    uint32_t old = 0xA5A5A5A5;
    REG(0x40020800) = old;
    REG(0x4002080C) = old;
    REG(0x40020810) = 0;
    REG(0x40013810) = old;
    REG(0x40013C00) = 0;
    initMotorEncoder();
    assert(ahbClock == RCC_AHB1Periph_GPIOC && apbClock == RCC_APB2Periph_SYSCFG);
    assert(REG(0x40020800) == (old & ~0xF00000U));
    assert(REG(0x4002080C) == (old & ~0xF00000U));
    assert(REG(0x40013810) == ((old & ~0xFF00U) | 0x2200U));
    assert(REG(0x40013C00) == 0xC00 && REG(0x40013C08) == 0xC00 && REG(0x40013C0C) == 0xC00);
    assert(REG(0xE000E104) == 0x100);
    REG(0x40020810) = 0x400; REG(0x40013C14) = 0x400;
    EXTI15_10_IRQHandler();
    assert(encoderCount == 1 && readMotorEncoderPins() == 1);
    REG(0x40020810) = 0xC00; REG(0x40013C14) = 0x800;
    EXTI15_10_IRQHandler();
    assert(encoderCount == 2 && readMotorEncoderPins() == 3);
    REG(0x40013C14) = 0x1000;
    EXTI15_10_IRQHandler();
    assert(encoderCount == 2 && REG(0x40013C14) == 0x1000);
    initFanTachInterrupt();
    REG(0x40020810) = 0x800;
    REG(0x40013C14) = 0x1800; // Encoder B and fan tach pending in the same interrupt.
    EXTI15_10_IRQHandler();
    assert(encoderCount == 3 && readFanTachPulses() == 1);
    puts("PASS: PC10/PC11 input configuration, EXTI port routing, interrupt count and unrelated pin preservation.");
    checkGameArm();
    for(uint32_t profile = 1; profile <= 5; profile++)
    {
        resetTest();
        calibrate(100);
        handlePositionCommand((char)('0' + profile), 0, 1, 0);
        assert(tuningProfile == profile);
        assert(velocityInterval == (profile == 1 ? 10000U : 400000U));
        assert(positionKp == (profile <= 2 ? 20.0f : profile == 4 ? 5.0f : 10.0f));
        assert(positionKd == (profile == 5 ? 0.8f : 0.4f));
        handlePositionCommand('m', 0, 1, 0);
        handlePositionCommand('1', 0, 1, 0);
        assert(tuningProfile == profile); // Cannot change gains during movement.
        encoderCount = 1;
        runPositionTest(10000, 0, 0);
        assert(measuredVelocity == (profile == 1 ? 100.0f : 0.0f));
        if(profile != 1)
        {
            runPositionTest(400000, 0, 0);
            assert(measuredVelocity == 2.5f);
        }
    }
    for(int direction = -1; direction <= 1; direction += 2)
    {
        resetTest();
        calibrated = 1;
        travelCounts = POSITION_TRAVEL_COUNTS;
        encoderDirection = 0;
        handlePositionCommand('m', 0, 1, 0);
        runPositionTest(100000, 1, 0);
        assert(state == MOVING && appliedPower > 0);
        encoderCount = direction;
        runPositionTest(110000, 0, 0);
        assert(state == MOVING && encoderDirection == direction && previousPosition == 1);
    }
    resetTest();
    updateEncoderCount(1); updateEncoderCount(3);
    updateEncoderCount(2); updateEncoderCount(0);
    assert(encoderCount == 4);
    updateEncoderCount(2); updateEncoderCount(3);
    updateEncoderCount(1); updateEncoderCount(0);
    assert(encoderCount == 0);
    updateEncoderCount(3); updateEncoderCount(3); updateEncoderCount(0);
    assert(encoderCount == 0); // Repeated states and invalid two-bit changes.

    resetTest();
    handlePositionCommand('m', 0, 1, 0);
    assert(state == STOPPED && appliedPower == 0);
    handlePositionCommand('c', 0, 0, 0);
    assert(state == STOPPED);
    handlePositionCommand('c', 0, 1, 0);
    runPositionTest(1000, 0, 1);
    assert(calibrated == 0 && state == STOPPED);

    for(int direction = -1; direction <= 1; direction += 2)
    {
        resetTest();
        calibrate(100 * direction);
        assert(encoderDirection == direction);
        handlePositionCommand('m', 0, 0, 0);
        assert(state == STOPPED);
        uint32_t start = 0xFFF00000U; // Run across Timer 2 wraparound.
        handlePositionCommand('m', start, 1, 0);
        assert(state == MOVING && appliedPower == 0);
        // Synthetic readings follow the intended travel, with discrete counts.
        for(uint32_t time = 10000; time < POSITION_TRAVEL_TIME_US; time += 10000)
        {
            encoderCount = (int32_t)(time / 400000) * direction;
            runPositionTest(start + time, time < 400000, 0);
            assert(state == MOVING);
            assert(appliedPower >= 0 && appliedPower <= POSITION_MAX_POWER);
        }
        encoderCount = 100 * direction;
        runPositionTest(start + POSITION_TRAVEL_TIME_US, 0, 0);
        assert(state == STOPPED && appliedPower == 0);
        assert(elapsedTime == POSITION_TRAVEL_TIME_US);
    }

    resetTest(); calibrate(100);
    handlePositionCommand('m', 0, 1, 0);
    runPositionTest(100000, 1, 0);
    assert(appliedPower > 0);
    handlePositionCommand('x', 100001, 1, 0);
    assert(state == STOPPED && appliedPower == 0);
    assert(stoppedPower > 0 && stoppedPower <= POSITION_MAX_POWER);

    handlePositionCommand('m', 200000, 1, 0);
    assert(stoppedPower == 0);
    runPositionTest(300000, 0, 1);
    assert(state == STOPPED && appliedPower == 0 && elapsedTime == 100000);

    handlePositionCommand('m', 400000, 1, 0);
    encoderCount = -2;
    runPositionTest(410000, 0, 0);
    assert(state == STOPPED && appliedPower == 0);

    resetTest(); calibrate(100);
    handlePositionCommand('m', 0, 1, 0);
    runPositionTest(100000, 1, 0);
    assert(appliedPower > 0);
    runPositionTest(100000 + POSITION_NO_MOVEMENT_TIMEOUT_US, 1, 0);
    assert(state == STOPPED && appliedPower == 0);
    assert(stoppedPower > 0 && stoppedPower <= POSITION_MAX_POWER);

    handlePositionCommand('m', 3000000, 1, 0);
    runPositionTest(3000000 + POSITION_TRAVEL_TIME_US + POSITION_FINISH_TIMEOUT_US, 0, 0);
    assert(state == STOPPED && appliedPower == 0);
    puts("PASS: encoder directions, invalid transitions, calibration, start interlock, 40-second ramp, wraparound, configured PWM ceiling, x/END/direction/no-motion/timeout stops.");
}
