#include "config_sensor.h"
#include "game_config.h"
#include "game_services.h"
#include "game_stateMachine.h"
#include "led.h"
#include "motor.h"
#include "sensors.h"
#include "serial.h"
#include "stm32f446xx_timer_mort.h"

#define PRINT_INTERVAL_US 250000U

int main(void)
{
    enum PumpState state = PUMP_WAIT_FOR_MINIMUM;
    uint32_t strokes = 0;
    uint32_t lever = 0;
    uint32_t hand = 0;
    uint32_t distance;
    uint32_t now, lastSample, lastPrint;
    const struct GameStatus *status = readGameStatus();

    initTimer2();
    initFan();
    initMotor();
    initAirLEDs();
    initTargetLEDs();
    initSensors();
    initServices();  // Start empty with fan and motor off.
    initSerial();
    lastSample = lastPrint = readTimer2();

    while(1)
    {
        now = readTimer2();
        if(now - lastSample >= SENSOR_CHECK_INTERVAL_US)
        {
            lastSample = now;
            lever = readLeverSensor();  // PC3, CN11 pin 37
            hand = readHandSensor();    // PC0, CN11 pin 38
            if(advancePumpStroke(&state, leverLimit(lever)))
            {
                strokes++;
                addAir();
            }
        }

        if(now - lastPrint >= PRINT_INTERVAL_US && beginSerialMessage())
        {
            lastPrint = now;
            distance = calculateSharpDistanceCm(hand);
            writeSerialText("Hand: ");
            if(distance == 0)
            {
                writeSerialText("out of range");
            }
            else
            {
                writeSerialNumber(distance);
                writeSerialText(" cm");
            }
            writeSerialText(" (ADC ");
            writeSerialNumber(hand);
            writeSerialText(") | Lever ADC: ");
            writeSerialNumber(lever);
            if(state == PUMP_WAIT_FOR_MINIMUM) writeSerialText(" | Start low");
            else if(state == PUMP_WAIT_FOR_MAXIMUM) writeSerialText(" | Crank to high");
            else writeSerialText(" | Return to low");
            writeSerialText(" | Strokes: ");
            writeSerialNumber(strokes);
            writeSerialText(" | Pump: ");
            writeSerialNumber(status->pumpCount);
            writeSerialText("/");
            writeSerialNumber(PUMPS_PER_AIR_LED);
            writeSerialText(" | Air: ");
            writeSerialNumber(status->airLevel);
            writeSerialText("%\r\n");
        }
        serviceSerialOutput();
    }
}
