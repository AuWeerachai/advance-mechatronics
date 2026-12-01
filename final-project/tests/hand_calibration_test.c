// Hand calibration test: prints the hand sensor every 100 ms over serial (115200).
// Line format: H,<raw ADC>,<distance cm>   (distance 0 = out of sensor range)
// Fan and motor stay OFF.
#include "motor.h"
#include "sensors.h"
#include "serial.h"
#include "stm32f446xx_timer_mort.h"

int main(void)
{
    uint32_t now;
    uint32_t lastPrint;
    uint32_t raw;

    initTimer2();
    initFan();   // Fan OFF.
    initMotor(); // Motor OFF.
    initSensors();
    initSerial();
    lastPrint = readTimer2();

    while(1)
    {
        now = readTimer2();
        if(now - lastPrint >= 100000 && beginSerialMessage() != 0)
        {
            lastPrint = now;
            raw = readHandSensor();
            writeSerialText("H,");
            writeSerialNumber(raw);
            writeSerialText(",");
            writeSerialNumber(calculateSharpDistanceCm(raw));
            writeSerialText("\r\n");
        }
        serviceSerialOutput();
    }
}
