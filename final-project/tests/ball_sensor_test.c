#include "led.h"
#include "motor.h"
#include "sensors.h"
#include "serial.h"
#include "stm32f446xx_gpio_mort.h"
#include "stm32f446xx_timer_mort.h"

#define BALL_PRINT_INTERVAL_US 200000U

// Ball SHARP output: A0 / PA3, also available on CN12 pin 37.
// Target LED1 = top, LED2 = middle, LED3 = bottom.
int main(void)
{
    uint32_t now;
    uint32_t previousPrint;
    uint32_t reading;
    uint32_t distance;

    initTimer2();
    initFan(); // Fan drive OFF during measurement.
    initMotor(); // Motor drive OFF during measurement.
    initAirLEDs();
    initSensors();
    initSerial();
    previousPrint = readTimer2();

    while(1)
    {
        now = readTimer2();
        if(now - previousPrint >= BALL_PRINT_INTERVAL_US && beginSerialMessage() != 0)
        {
            previousPrint = now;
            reading = readBallSensor();
            distance = calculateBallDistanceMm(reading);

            writeSerialText("Ball A0 / PA3 | ADC: ");
            writeSerialNumber(reading);
            writeSerialText(" | Ball center: ");
            if(distance == 0)
            {
                writeSerialText("out of range");
            }
            else
            {
                writeSerialNumber(distance / 10);
                writeSerialText(".");
                writeSerialNumber(distance % 10);
                writeSerialText(" cm");
            }
            writeSerialText("\r\n");
        }
        serviceSerialOutput();
    }
}
