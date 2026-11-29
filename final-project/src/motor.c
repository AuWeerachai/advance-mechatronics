#include "config_output.h"
#include "motor.h"
#include "stm32f446xx_gpio_mort.h"
#include "stm32f446xx_timer_mort.h"

void initFan(void)
{
    initTimer1FanPWM();       // Prepare 25 kHz PWM at 0% duty.
    initGpioE9AsFanOutput();  // Connect Timer 1 channel 1 to D6 / PE9, open-drain.
}

void writeFanDuty(uint32_t duty)
{
    // Control the fan's PWM input: 0 = LOW, 1000 = released HIGH by its pull-up.
    writeTimer1FanDuty(duty);
}

void initMotor(void)
{
    initGpioC12D2AsMotorOutputs(); // Direction inputs start LOW.
    initTimer10MotorPWM();        // Enable PWM starts at 0% duty.
    initGpioF6AsMotorPWM();       // PF6 AF3 connects to Timer 10 channel 1.
}

void writeMotorPower(int32_t power)
{
    uint32_t duty;

    if(power > (int32_t)MOTOR_DUTY_SCALE)
    {
        power = (int32_t)MOTOR_DUTY_SCALE;
    }
    else if(power < -(int32_t)MOTOR_DUTY_SCALE)
    {
        power = -(int32_t)MOTOR_DUTY_SCALE;
    }

    // Apply zero enable duty before changing the two direction inputs.
    writeTimer10MotorDuty(0);
    writeGpioMotor1A(0);
    writeGpioMotor2A(0);
    duty = 0;
    if(power > 0)
    {
        writeGpioMotor1A(1);
        duty = (uint32_t)power;
    }
    else if(power < 0)
    {
        writeGpioMotor2A(1);
        duty = (uint32_t)(-power);
    }
    writeTimer10MotorDuty(duty);
}
