#include "led.h"
#include "motor.h"
#include "sensors.h"
#include "serial.h"
#include "stm32f446xx_gpio_mort.h"
#include "stm32f446xx_timer_mort.h"

#define PRINT_INTERVAL_US 200000

int main(void)
{
    uint32_t startBlocked;
    uint32_t endBlocked;
    uint32_t now;
    uint32_t previousPrint;

    initTimer2();
    initFan();
    initMotor();
    initAirLEDs();
    initGpioC8AsInput();
    initGpioC9AsInput();
    initSerial();
    previousPrint = readTimer2();

    while(1)
    {
        startBlocked = readClockStart();
        endBlocked = readClockEnd();
        writeGpioOutput(GPIOD_BASE_MORT, 0x10, startBlocked); // LED1 / PD4: START blocked.
        writeGpioOutput(GPIOD_BASE_MORT, 0x08, endBlocked);   // LED10 / PD3: END blocked.

        now = readTimer2();
        if(now - previousPrint >= PRINT_INTERVAL_US)
        {
            if(beginSerialMessage() != 0)
            {
                previousPrint = now;
                writeSerialText("Clock START PC8: ");
                writeSerialNumber(startBlocked);
                writeSerialText(" | END PC9: ");
                writeSerialNumber(endBlocked);
                writeSerialText(" (0=clear, 1=blocked)\r\n");
            }
        }
        serviceSerialOutput();
    }
}
