#include "config_output.h"
#include "config_sensor.h"
#include "fan_control.h"
#include "game_config.h"
#include "sensors.h"
#include "led.h"
#include "motor.h"
#include "serial.h"
#include "stm32f446xx_gpio_mort.h"
#include "stm32f446xx_interruptcontroller_mort.h"
#include "stm32f446xx_timer_mort.h"

#define FAN_TEST_PRINT_US FAN_TACH_INTERVAL_US

int main(void)
{
    uint32_t handMode = 0;
    uint32_t handDistance = 0;
    uint32_t previousHandTime;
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
    initSensors(); // Includes PD12 tachometer and hand ADC.
    initFanControl();
    initSerial();
    previousPrint = readTimer2();
    previousTachTime = previousPrint;
    previousHandTime = previousPrint;
    previousTachCount = readFanTachPulses();

    while(1)
    {
        if(readSerialCharacter(&command) != 0)
        {
            // Digits request a fraction of maximum RPM; PID chooses the PWM duty.
            if(command >= '0' && command <= '9')
            {
                handMode = 0;
                setFanTargetRPM((uint32_t)(command - '0') * FAN_MAX_RPM / 10);
                printPending = 1;
            }
            else if(command == 'f')
            {
                handMode = 0;
                setFanTargetRPM(FAN_MAX_RPM);
                printPending = 1;
            }
            else if(command == 'h')
            {
                handMode = 1;
                printPending = 1;
            }
            else if(command == 'x')
            {
                handMode = 0;
                setFanTargetRPM(0);
                printPending = 1;
            }
        }

        now = readTimer2();
        if(handMode != 0 && now - previousHandTime >= SENSOR_CHECK_INTERVAL_US)
        {
            previousHandTime = now;
            handDistance = calculateSharpDistanceCm(readHandSensor());
            uint32_t request = calculateHandFanDuty(handDistance, 0);
            setFanTargetRPM(request * FAN_MAX_RPM / FAN_DUTY_SCALE);
        }
        elapsed = now - previousTachTime;
        if(elapsed >= FAN_TACH_INTERVAL_US)
        {
            count = readFanTachPulses();
            pulses = (count - previousTachCount) & (uint32_t)0xFFFF;
            // RPM = pulses / elapsed seconds * 60 / pulses per revolution.
            rpm = pulses * 60000U / (elapsed / 1000U) / FAN_TACH_PULSES_PER_REVOLUTION;
            updateFanRPM(rpm);
            previousTachTime = now;
            previousTachCount = count;
            printPending = 1;
        }
        if((printPending != 0 || now - previousPrint >= FAN_TEST_PRINT_US)
           && beginSerialMessage() != 0)
        {
            previousPrint = now;
            printPending = 0;
            writeSerialText("Target RPM: ");
            writeSerialNumber(readFanTargetRPM());
            writeSerialText(" | PWM: ");
            writeSerialNumber(readFanDuty() * 100 / FAN_DUTY_SCALE);
            writeSerialText("% | RPM: ");
            writeSerialNumber(rpm);
            writeSerialText(" | Duty /1000: ");
            writeSerialNumber(readFanDuty());
            writeSerialText(" | Hand mode: ");
            writeSerialNumber(handMode);
            writeSerialText(" | Hand cm: ");
            writeSerialNumber(handDistance);
            writeSerialText(" | 0-9: speed, f: max, h: hand, x: stop\r\n");
        }
        serviceSerialOutput();
    }
}
