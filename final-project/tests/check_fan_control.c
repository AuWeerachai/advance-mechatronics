#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include "fan_control.h"
#include "config_output.h"

static uint32_t now, duty;
uint32_t readTimer2(void) { return now; }
void writeFanDuty(uint32_t value) { assert(value <= 1000); duty = value; }

// Approximate the measured fan curve; used only by this host simulation.
static double plant(uint32_t pwm)
{
    const uint32_t commands[] = {100, 200, 300, 500, 700, 1000};
    const uint32_t speeds[] = {0, 600, 1800, 3660, 5100, 6400};
    if(pwm <= commands[0]) return 0;
    for(unsigned i = 1; i < 6; i++)
        if(pwm <= commands[i])
            return speeds[i-1] + (double)(pwm-commands[i-1])
                   * (speeds[i]-speeds[i-1]) / (commands[i]-commands[i-1]);
    return 6400;
}

int main(void)
{
    // A new height request must not erase the RPM controller's correction
    // between its scheduled updates. Startup and stop still act immediately.
    now = 0;
    initFanControl();
    setFanTargetRPM(3200);
    now += 50000;
    updateFanRPM(3200);
    now += 50000;
    updateFanRPM(3300);
    uint32_t correctedDuty = duty;
    assert(correctedDuty < 440);
    setFanTargetRPM(3201);
    assert(readFanTargetRPM() == 3201);
    assert(duty == correctedDuty);
    setFanTargetRPM(0);
    assert(duty == 0);

    now = UINT32_MAX - 500000;
    initFanControl();
    assert(duty == 0 && readFanTargetRPM() == 0);
    updateFanFromHand(20, 100); assert(duty == 531);
    updateFanFromHand(37, 100); assert(duty == 765);
    updateFanFromHand(54, 100); assert(duty == 1000);
    updateFanFromHand(70, 1); assert(duty == 1000);
    updateFanFromHand(70, 0); assert(duty == 0);
    updateFanFromHand(0, 100); assert(duty == 0);
    setFanTargetRPM(1); assert(readFanTargetRPM() == FAN_MIN_RUNNING_RPM);
    setFanTargetRPM(UINT32_MAX); assert(readFanTargetRPM() == FAN_MAX_RPM);
    setFanTargetRPM(0);
    // No tach pulses during startup must not wind the output up to full duty.
    setFanTargetRPM(3200);
    for(unsigned i = 0; i < 8; i++)
    {
        now += 500000;
        updateFanRPM(0);
        assert(duty == 440);
    }
    setFanTargetRPM(0);
    // Recorded failure: after a startup delay, 60 RPM caused a large I jump.
    // Sparse early pulses must not raise the 4000-RPM command to 70% duty.
    setFanTargetRPM(4000);
    for(unsigned i = 0; i < 6; i++)
    {
        now += 500000;
        updateFanRPM(0);
    }
    for(unsigned i = 0; i < 6; i++)
    {
        now += 500000;
        updateFanRPM(60);
        assert(duty < 580);
    }
    now += 500000;
    updateFanRPM(2340);
    assert(duty < 580);
    now += 500000;
    updateFanRPM(4260);
    assert(duty < 580);
    setFanTargetRPM(0);
    double speed = 0;
    const uint32_t targets[] = {640, 3200, 5120, 1280, 6400, 0};
    for(unsigned t = 0; t < 6; t++)
    {
        setFanTargetRPM(targets[t]);
        for(unsigned i = 0; i < 100; i++)
        {
            speed += (plant(duty) - speed) * 0.5;
            now += 500000;
            int32_t measured = (int32_t)speed + (i % 2 ? 30 : -30);
            updateFanRPM(measured > 0 ? (uint32_t)measured : 0);
        }
        double error = speed - targets[t];
        assert(error > -130 && error < 130);
        printf("PID simulation: target %u, actual %.0f, duty %u/1000\n", targets[t], speed, duty);
    }
    // Sustained saturation must recover; zero request must always override feedback.
    setFanTargetRPM(FAN_MAX_RPM);
    for(unsigned i = 0; i < 100; i++) { now += 500000; updateFanRPM(0); }
    setFanTargetRPM(1280);
    for(unsigned i = 0; i < 100; i++)
    {
        speed += (plant(duty) * 0.85 - speed) * 0.5;
        now += 500000;
        updateFanRPM((uint32_t)speed);
    }
    assert(speed > 1150 && speed < 1410);
    setFanTargetRPM(0);
    now += 500000; updateFanRPM(5000);
    assert(duty == 0 && readFanTargetRPM() == 0);
    puts("PASS: fan PID speed changes, measurement noise, load change, saturation recovery, timer wrap, hand/air limits and stop.");
}
