// configs, motor api and gpio/timer drivers
#include "config_output.h"
#include "motor.h"
#include "stm32f446xx_gpio_mort.h"
#include "stm32f446xx_timer_mort.h"

// set up the fan pwm
void initFan(void)
{
    initTimer1FanPWM();       // Prepare 25 kHz PWM at 0% duty.
    initGpioE9AsFanOutput();  // Connect Timer 1 channel 1 to D6 / PE9, open-drain.
}

// set fan pwm duty, 0 to 1000
void writeFanDuty(uint32_t duty)
{
    // Control the fan's PWM input: 0 = LOW, 1000 = released HIGH by its pull-up.
    writeTimer1FanDuty(duty);
}

// set up the clock arm motor pins and pwm
void initMotor(void)
{
    initGpioC12D2AsMotorOutputs(); // Direction inputs start LOW.
    initTimer10MotorPWM();        // Enable PWM starts at 0% duty.
    initGpioF6AsMotorPWM();       // PF6 AF3 connects to Timer 10 channel 1.
}

// signed power: + forward, - reverse, 0 stop
void writeMotorPower(int32_t power)
{
    // unsigned pwm duty
    uint32_t duty;

    // clamp to max forward
    if(power > (int32_t)MOTOR_DUTY_SCALE)
    {
        // clamp
        power = (int32_t)MOTOR_DUTY_SCALE;
    }
    // clamp to max reverse
    else if(power < -(int32_t)MOTOR_DUTY_SCALE)
    {
        // clamp
        power = -(int32_t)MOTOR_DUTY_SCALE;
    }

    // Apply zero enable duty before changing the two direction inputs.
    writeTimer10MotorDuty(0);
    // both direction pins low
    writeGpioMotor1A(0);
    writeGpioMotor2A(0);
    // default to off
    duty = 0;
    // forward
    if(power > 0)
    {
        // set direction 1A
        writeGpioMotor1A(1);
        // duty is the power
        duty = (uint32_t)power;
    }
    // reverse
    else if(power < 0)
    {
        // set direction 2A
        writeGpioMotor2A(1);
        // duty is the magnitude
        duty = (uint32_t)(-power);
    }
    // apply the duty
    writeTimer10MotorDuty(duty);
}
