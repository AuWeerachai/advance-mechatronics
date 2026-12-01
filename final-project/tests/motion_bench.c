#include "config_output.h"
#include "config_sensor.h"
#include "fan_control.h"
#include "sensors.h"
#include "led.h"
#include "motor.h"
#include "serial.h"
#include "stm32f446xx_interruptcontroller_mort.h"
#include "stm32f446xx_timer_mort.h"

#define BENCH_SPEED_INTERVAL_US 50000U
#define BENCH_PRINT_INTERVAL_US 20000U
#define BENCH_COMMAND_TIMEOUT_US 500000U
#define BENCH_RUN_LIMIT_US 120000000U
#define BENCH_ADC_CEILING 3200U

int main(void)
{
    uint32_t now;
    uint32_t previousSample;
    uint32_t previousSpeed;
    uint32_t previousPrint;
    uint32_t lastCommand = 0;
    uint32_t runStart = 0;
    uint32_t running = 0;
    uint32_t distanceMode = 0;
    uint32_t lastValidBall = 0;
    uint32_t stopReason = 0;
    uint32_t readingNumber = 0;
    uint32_t number = 0;
    uint32_t adc = 0;
    uint32_t raw = 0;
    uint32_t band = 0;
    uint32_t period;
    uint32_t rpm = 0;
    char command;

    initTimer2();
    initFan();
    initMotor();
    initAirLEDs();
    initTargetLEDs();
    initSensors();
    resetBallFilter();
    initFanControl();
    initSerial();
    previousSample = previousSpeed = previousPrint = readTimer2();

    while(1)
    {
        now = readTimer2();
        if(readSerialCharacter(&command) != 0)
        {
            if(command == 'x')
            {
                setFanTargetRPM(0);
                running = readingNumber = stopReason = 0;
                distanceMode = 0;
            }
            else if(command == 'd' && running == 0)
            {
                // The distance demo uses the replacement Sharp calibration.
                distanceMode = 1;
                lastValidBall = now;
                readingNumber = 0;
            }
            else if(command == 'r')
            {
                number = 0;
                readingNumber = 1;
            }
            else if(readingNumber != 0 && command >= '0' && command <= '9')
            {
                number = number * 10 + (uint32_t)(command - '0');
                if(number > FAN_MAX_RPM) number = FAN_MAX_RPM;
            }
            else if(readingNumber != 0 && (command == '\n' || command == '\r'))
            {
                readingNumber = 0;
                if(stopReason == 0)
                {
                    if(running == 0 && number != 0)
                    {
                        runStart = now;
                        running = 1;
                    }
                    lastCommand = now;
                    setFanTargetRPM(number);
                }
            }
            else
            {
                readingNumber = 0;
            }
        }
        if(now - previousSample >= SENSOR_CHECK_INTERVAL_US)
        {
            previousSample = now;
            raw = readBallSensor();
            band = updateBallFilter(raw);
            adc = readFilteredBallSensor();
            if(raw >= BALL_ADC_MIN && raw <= BALL_ADC_MAX) lastValidBall = now;
            writeTargetLED(1, distanceMode == 0 && band == 1);
            writeTargetLED(2, distanceMode == 0 && band == 2);
            writeTargetLED(3, distanceMode == 0 && band == 3);
        }
        if(running != 0)
        {
            if(now - lastCommand >= BENCH_COMMAND_TIMEOUT_US) stopReason = 1;
            if(now - runStart >= (distanceMode ? 330000000U : BENCH_RUN_LIMIT_US)) stopReason = 2;
            if(distanceMode != 0 && now - lastValidBall >= 300000U) stopReason = 3;
            if(distanceMode == 0 && adc > BENCH_ADC_CEILING) stopReason = 3;
            if(stopReason != 0)
            {
                setFanTargetRPM(0);
                running = 0; // A new 'x' is required to clear the stop latch.
            }
        }
        if(now - previousSpeed >= BENCH_SPEED_INTERVAL_US)
        {
            previousSpeed = now;
            period = readFanTachPeriodUs();
            rpm = period == 0 ? 0 : 60000000U / FAN_TACH_PULSES_PER_REVOLUTION / period;
            updateFanRPM(rpm);
        }
        if(now - previousPrint >= BENCH_PRINT_INTERVAL_US && beginSerialMessage() != 0)
        {
            previousPrint = now;
            writeSerialText(distanceMode ? "D " : "M "); writeSerialNumber(now);
            writeSerialText(" "); writeSerialNumber(raw);
            writeSerialText(" "); writeSerialNumber(adc);
            writeSerialText(" "); writeSerialNumber(rpm);
            writeSerialText(" "); writeSerialNumber(readFanTargetRPM());
            writeSerialText(" "); writeSerialNumber(readFanDuty());
            writeSerialText(" "); writeSerialNumber(distanceMode ? calculateBallDistanceMm(adc) : band);
            writeSerialText(" "); writeSerialNumber(stopReason);
            writeSerialText("\r\n");
        }
        serviceSerialOutput();
    }
}
