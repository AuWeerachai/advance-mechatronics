// Clock motor test: drives the motor forward, stops, reverses, stops (1 s each).
#include "motor.h"
#include "stm32f446xx_timer_mort.h"

int main(void)
{
    initTimer2();
    initMotor();

    while(1)
    {
        writeMotorPower(50);   // 5% forward.
        delayMicroseconds(1000000);
        writeMotorPower(0);
        delayMicroseconds(1000000);
        writeMotorPower(-50);  // 5% reverse.
        delayMicroseconds(1000000);
        writeMotorPower(0);
        delayMicroseconds(1000000);
    }
}
