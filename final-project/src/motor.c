#include "config_output.h"
#include "motor.h"
#include "stm32f446xx_gpio_mort.h"
#include "stm32f446xx_timer_mort.h"

// set up the fan PWM on PE9
void initFan(void)
{
    initTimer1FanPWM();       // start Timer 1 at 25 kHz and 0% duty
    initGpioE9AsFanOutput();  // connect channel 1 to PE9 (D6), open-drain
}

// set up the clock arm direction pins and enable PWM
void initMotor(void)
{
    initGpioC12D2AsMotorOutputs();  // start PC12 (1A) and PD2 (2A) LOW
    initTimer10MotorPWM();          // start Timer 10 at 30 kHz and 0% duty
    initGpioF6AsMotorPWM();         // connect channel 1 to PF6, the driver enable pin
}

// set fan PWM duty, 0 to 1000 = 0% to 100% HIGH time
void writeFanDuty(uint32_t duty)
{
    writeTimer1FanDuty(duty);  // 0 holds PE9 LOW, 1000 lets the pull-up hold it HIGH
}

// drive the clock arm forward (+), reverse (-), or stop (0)
void writeMotorPower(int32_t power)
{
    uint32_t duty;

    if(power > (int32_t)MOTOR_DUTY_SCALE)        // # IF forward power exceeds full duty
    {
        power = (int32_t)MOTOR_DUTY_SCALE;       // limit forward duty to 100%
    }
    else if(power < -(int32_t)MOTOR_DUTY_SCALE)  // # IF reverse power exceeds full duty
    {
        power = -(int32_t)MOTOR_DUTY_SCALE;      // keep the reverse sign at 100% duty
    }

    writeTimer10MotorDuty(0);                    // disable the driver before changing direction
    writeGpioMotor1A(0);                         // PC12 LOW, clear 1A
    writeGpioMotor2A(0);                         // PD2 LOW, clear 2A
    duty = 0;                                    // leave PWM off for a stop command

    if(power > 0)                                // # IF forward power was requested
    {
        writeGpioMotor1A(1);                     // PC12 HIGH selects forward
        duty = (uint32_t)power;                  // use the positive power as PWM duty
    }
    else if(power < 0)                           // # IF reverse power was requested
    {
        writeGpioMotor2A(1);                     // PD2 HIGH selects reverse
        duty = (uint32_t)(-power);               // use the magnitude as PWM duty
    }

    writeTimer10MotorDuty(duty);                 // apply the selected duty to PF6
}
