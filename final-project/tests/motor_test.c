#include "led.h"
#include "motor.h"
#include "sensors.h"
#include "serial.h"
#include "stm32f446xx_gpio_mort.h"
#include "stm32f446xx_timer_mort.h"

#define MOTOR_TEST_POWER 5
#define PRINT_INTERVAL_US 200000

int main(void)
{
    uint32_t running = 0;
    uint32_t startTime = 0;
    uint32_t elapsedTime = 0;
    uint32_t previousPrint;
    uint32_t now;
    uint32_t startBlocked;
    uint32_t endBlocked;
    char command;
    const char * stopReason = "waiting for m";

    initTimer2();
    initFan();
    initMotor();
    initAirLEDs();
    initGpioC8AsInput();
    initGpioC9AsInput();
    initSerial();
    previousPrint = readTimer2();

    if(beginSerialMessage() != 0)
    {
        writeSerialText("Motor test: m = continuous 0.5% duty, x = stop. START and END are displayed only.\r\n");
    }

    while(1)
    {
        now = readTimer2();
        startBlocked = readClockStart();
        endBlocked = readClockEnd();
        if(running != 0)
        {
            elapsedTime = now - startTime;
        }

        if(readSerialCharacter(&command) != 0)
        {
            if(command == 'x')
            {
                writeMotorPower(0);
                running = 0;
                stopReason = "received x";
            }
            else if(command == 'm' && running == 0)
            {
                startTime = now;
                elapsedTime = 0;
                writeMotorPower(MOTOR_TEST_POWER);
                running = 1;
                stopReason = "none";
            }
        }

        writeGpioOutput(GPIOD_BASE_MORT, 0x10, startBlocked); // LED1: START blocked.
        writeGpioOutput(GPIOD_BASE_MORT, 0x08, endBlocked);   // LED10: END blocked.

        if(now - previousPrint >= PRINT_INTERVAL_US)
        {
            if(beginSerialMessage() != 0)
            {
                previousPrint = now;
                writeSerialText("Motor: ");
                if(running != 0)
                {
                    writeSerialText("RUNNING");
                }
                else
                {
                    writeSerialText("STOPPED");
                }
                writeSerialText(" | START: ");
                writeSerialNumber(startBlocked);
                writeSerialText(" | END: ");
                writeSerialNumber(endBlocked);
                writeSerialText(" | Elapsed: ");
                writeSerialNumber(elapsedTime / 1000);
                writeSerialText(" ms");
                writeSerialText(" | Stop reason: ");
                writeSerialText(stopReason);
                writeSerialText("\r\n");
            }
        }
        serviceSerialOutput();
    }
}
