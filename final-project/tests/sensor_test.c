// Sensor test: prints raw ADC readings and the start button over serial (115200 baud).
#include "sensors.h"
#include "serial.h"
#include "stm32f446xx_timer_mort.h"

int main(void)
{
    uint32_t previousPrint;

    initTimer2();
    initSensors();
    initSerial();
    previousPrint = readTimer2();

    while(1)
    {
        if(readTimer2() - previousPrint >= 200000 && beginSerialMessage() != 0)
        {
            previousPrint = readTimer2();
            writeSerialText("Ball: ");
            writeSerialNumber(readBallSensor());
            writeSerialText(" | Hand: ");
            writeSerialNumber(readHandSensor());
            writeSerialText(" | Lever: ");
            writeSerialNumber(readLeverSensor());
            writeSerialText(" | Button: ");
            writeSerialNumber(readStartButton());
            writeSerialText("\r\n");
        }
        serviceSerialOutput();
    }
}
