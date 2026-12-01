#include "config_output.h"
#include "config_sensor.h"
#include "led.h"
#include "motor.h"
#include "serial.h"
#include "stm32f446xx_gpio_mort.h"
#include "stm32f446xx_interruptcontroller_mort.h"
#include "stm32f446xx_timer_mort.h"

#define FAN_TEST_PRINT_US 1000000U

int main(void)
{
    uint32_t duty = 0;
    uint32_t now;
    uint32_t previousPrint;
    uint32_t printPending = 1;
    uint32_t previousTachTime;
    uint32_t previousTachCount;
    uint32_t count;
    uint32_t pulses;
    uint32_t elapsed;
    uint32_t rpm = 0;
    char command;

    initTimer2();
    initFan(); // Start with a 0% PWM command on PE9.
    initMotor(); // Keep the clock arm stopped.
    initAirLEDs();
    initTargetLEDs();
    initGpioD12AsFanTachInput(); // Yellow wire: PD12 with internal pull-up to 3.3 V.
    initFanTachInterrupt();
    initSerial();
    previousPrint = readTimer2();
    previousTachTime = previousPrint;
    previousTachCount = readFanTachPulses();

    while(1)
    {
        if(readSerialCharacter(&command) != 0)
        {
            // Each digit selects a duty: 1 = 10%, 5 = 50%, 9 = 90%.
            if(command >= '0' && command <= '9')
            {
                duty = (uint32_t)(command - '0') * FAN_DUTY_SCALE / 10;
                writeFanDuty(duty);
                printPending = 1;
            }
            else if(command == 'f')
            {
                duty = FAN_DUTY_SCALE; // Full duty: 100%.
                writeFanDuty(duty);
                printPending = 1;
            }
            else if(command == 'x')
            {
                duty = 0;
                writeFanDuty(duty);
                printPending = 1;
            }
        }

        now = readTimer2();
        elapsed = now - previousTachTime;
        if(elapsed >= FAN_TACH_INTERVAL_US)
        {
            count = readFanTachPulses();
            pulses = (count - previousTachCount) & (uint32_t)0xFFFF;
            // RPM = pulses / elapsed seconds * 60 / pulses per revolution.
            rpm = pulses * 60000U / (elapsed / 1000U) / FAN_TACH_PULSES_PER_REVOLUTION;
            previousTachTime = now;
            previousTachCount = count;
        }
        if((printPending != 0 || now - previousPrint >= FAN_TEST_PRINT_US)
           && beginSerialMessage() != 0)
        {
            previousPrint = now;
            printPending = 0;
            writeSerialText("Fan PWM: ");
            writeSerialNumber(duty * 100 / FAN_DUTY_SCALE);
            writeSerialText("% | RPM: ");
            writeSerialNumber(rpm);
            writeSerialText(" | 0-9: 0-90%, f: 100%, x: 0%\r\n");
        }
        serviceSerialOutput();
    }
}
