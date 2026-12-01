#include "config_sensor.h"
#include "led.h"
#include "motor.h"
#include "sensors.h"
#include "serial.h"
#include "stm32f446xx_gpio_mort.h"
#include "stm32f446xx_timer_mort.h"

#define TARGET_TEST_PRINT_US 200000U

int main(void)
{
    uint32_t now;
    uint32_t previousSample;
    uint32_t previousPrint;
    uint32_t reading = 0;
    uint32_t distance = 0;
    uint32_t topOn = 0;
    uint32_t middleOn = 0;
    uint32_t bottomOn = 0;
    uint32_t ballTarget;
    uint32_t logging = 0;
    uint32_t printInterval;
    char command;

    initTimer2();
    initFan(); // Fan OFF.
    initMotor(); // Motor OFF.
    initAirLEDs();
    initTargetLEDs();
    initSensors();
    resetBallFilter();
    initSerial();
    previousSample = readTimer2();
    previousPrint = previousSample;

    while(1)
    {
        now = readTimer2();
        if(readSerialCharacter(&command) != 0)
        {
            if(command == 't') logging = 1; // Timestamped CSV at the 10 ms sampling interval.
            if(command == 'v') logging = 0; // Normal readable output.
        }
        if(now - previousSample >= SENSOR_CHECK_INTERVAL_US)
        {
            previousSample = now;
            reading = readBallSensor();
            ballTarget = updateGameBallFilter(reading);
            distance = calculateBallDistanceMm(readFilteredBallSensor());
            topOn = ballTarget == 1;
            middleOn = ballTarget == 2;
            bottomOn = ballTarget == 3;
            writeTargetLED(1, topOn);
            writeTargetLED(2, middleOn);
            writeTargetLED(3, bottomOn);
        }
        printInterval = logging != 0 ? SENSOR_CHECK_INTERVAL_US : TARGET_TEST_PRINT_US;
        if(now - previousPrint >= printInterval && beginSerialMessage() != 0)
        {
            previousPrint = now;
            if(logging != 0)
            {
                writeSerialText("B,");
                writeSerialNumber(previousSample);
                writeSerialText(",");
                writeSerialNumber(reading);
                writeSerialText(",");
                writeSerialNumber(topOn);
                writeSerialText(",");
                writeSerialNumber(middleOn);
                writeSerialText(",");
                writeSerialNumber(bottomOn);
                writeSerialText(",");
                writeSerialNumber(readFilteredBallSensor());
                writeSerialText("\r\n");
            }
            else
            {
                writeSerialText("Ball ADC: ");
                writeSerialNumber(reading);
                writeSerialText(" | Filtered ADC: ");
                writeSerialNumber(readFilteredBallSensor());
                writeSerialText(" | Center: ");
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
                writeSerialText(" | Top: ");
                writeSerialNumber(topOn);
                writeSerialText(" | Middle: ");
                writeSerialNumber(middleOn);
                writeSerialText(" | Bottom: ");
                writeSerialNumber(bottomOn);
                writeSerialText("\r\n");
            }
        }
        serviceSerialOutput();
    }
}
