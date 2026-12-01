#include "config_output.h"
#include "ball_fan_test.h"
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

#define FAN_TEST_PRINT_US 50000U
#define FAN_TEST_RPM_STEP 100U

// Temporary automatic height test; the game's hand control is unchanged.
static uint32_t holdTarget;
static uint32_t holdResult; // 0 idle, 1 running, 2 passed, 3 position limit, 4 timeout.
static uint32_t holdStart;
static uint32_t previousControl;
static uint32_t previousADC;
static uint32_t previousBand;
static uint32_t windowTime;
static uint32_t acceptedTime;
static int32_t heightIntegral;
static int32_t filteredVelocity;

static void startBallHold(uint32_t target)
{
    holdTarget = target;
    holdResult = target == 0 ? 0 : 1;
    holdStart = readTimer2();
    previousControl = holdStart;
    previousADC = readFilteredBallSensor();
    previousBand = readBallTarget();
    windowTime = 0;
    acceptedTime = 0;
    heightIntegral = 0;
    filteredVelocity = 0;
    setFanTargetRPM(target == 0 ? 0 : 3840);
}

static void updateBallHold(uint32_t now, uint32_t adc, uint32_t band)
{
    uint32_t elapsed;
    uint32_t center;
    uint32_t ceiling;
    int32_t error;
    int32_t velocity;
    int32_t nextIntegral;
    int32_t wanted;

    if(holdResult != 1)
    {
        return;
    }
    elapsed = now - previousControl;
    if(elapsed < BALL_TEST_CONTROL_US)
    {
        return;
    }
    center = holdTarget == 1 ? BALL_TEST_TOP_ADC
             : holdTarget == 2 ? BALL_MIDDLE_ADC : BALL_BOTTOM_ADC;
    ceiling = holdTarget == 3 ? 2500 : holdTarget == 2 ? 3100 : 3150;
    if(adc < 500 || adc >= ceiling || elapsed > 3 * BALL_TEST_CONTROL_US)
    {
        holdResult = 3;
        setFanTargetRPM(0);
        return;
    }
    if(now - holdStart >= BALL_TEST_TIMEOUT_US)
    {
        holdResult = 4;
        setFanTargetRPM(0);
        return;
    }
    windowTime = windowTime + elapsed;
    if(previousBand == holdTarget)
    {
        acceptedTime = acceptedTime + elapsed;
    }
    previousBand = band;
    if(windowTime >= BALL_TEST_WINDOW_US)
    {
        if(acceptedTime >= BALL_TEST_REQUIRED_US && band == holdTarget)
        {
            holdResult = 2;
            setFanTargetRPM(0);
            return;
        }
        windowTime = 0;
        acceptedTime = 0;
    }

    velocity = ((int32_t)adc - (int32_t)previousADC) * 1000 / (int32_t)(elapsed / 1000);
    previousADC = adc;
    previousControl = now;
    if(velocity > BALL_TEST_MAX_VELOCITY) velocity = BALL_TEST_MAX_VELOCITY;
    if(velocity < -BALL_TEST_MAX_VELOCITY) velocity = -BALL_TEST_MAX_VELOCITY;
    filteredVelocity = (2 * filteredVelocity + velocity) / 3;
    // Use rising speed to reduce lift, without boosting from the SHARP false dip.
    velocity = filteredVelocity;
    if(velocity < 0) velocity = 0;
    error = (int32_t)center - (int32_t)adc;
    nextIntegral = heightIntegral;
    // Correct a small steady offset, without winding up during travel.
    if(error >= -BALL_TEST_INTEGRAL_ERROR_LIMIT && error <= BALL_TEST_INTEGRAL_ERROR_LIMIT
       && filteredVelocity >= -BALL_TEST_INTEGRAL_VELOCITY_LIMIT
       && filteredVelocity <= BALL_TEST_INTEGRAL_VELOCITY_LIMIT)
    {
        nextIntegral = heightIntegral + error * (int32_t)(elapsed / 1000);
    }
    if(nextIntegral > BALL_TEST_INTEGRAL_LIMIT * BALL_TEST_KI_DIVISOR)
        nextIntegral = BALL_TEST_INTEGRAL_LIMIT * BALL_TEST_KI_DIVISOR;
    if(nextIntegral < -BALL_TEST_INTEGRAL_LIMIT * BALL_TEST_KI_DIVISOR)
        nextIntegral = -BALL_TEST_INTEGRAL_LIMIT * BALL_TEST_KI_DIVISOR;
    wanted = BALL_TEST_HOVER_RPM + error * BALL_TEST_KP_NUMERATOR / BALL_TEST_KP_DIVISOR
             - BALL_TEST_KD_NUMERATOR * velocity / BALL_TEST_KD_DIVISOR
             + nextIntegral / BALL_TEST_KI_DIVISOR;
    if(wanted > BALL_TEST_MIN_RPM && wanted < BALL_TEST_MAX_RPM)
    {
        heightIntegral = nextIntegral;
    }
    if(adc > center + BALL_TEST_POSITION_MARGIN && wanted > BALL_TEST_HOVER_RPM - 100)
    {
        wanted = BALL_TEST_HOVER_RPM - 100;
    }
    if(wanted < BALL_TEST_MIN_RPM) wanted = BALL_TEST_MIN_RPM;
    if(wanted > BALL_TEST_MAX_RPM) wanted = BALL_TEST_MAX_RPM;
    setFanTargetRPM((uint32_t)wanted);
}

int main(void)
{
    uint32_t previousBallTime;
    uint32_t ballADC = 0;
    uint32_t ballTarget = 0;
    uint32_t requestedRPM;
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
    uint32_t readingRPM = 0;
    uint32_t parsedRPM = 0;
    uint32_t manualRPM = 0;
    uint32_t lastManualCommand = 0;

    initTimer2();
    initFan(); // Start with a 0% PWM command on PE9.
    initMotor(); // Keep the clock arm stopped.
    initAirLEDs();
    initTargetLEDs();
    initSensors(); // Includes PD12 tachometer and hand ADC.
    initFanControl();
    resetBallFilter();
    initSerial();
    previousPrint = readTimer2();
    previousTachTime = previousPrint;
    previousBallTime = previousPrint;
    previousTachCount = readFanTachPulses();

    while(1)
    {
        if(readSerialCharacter(&command) != 0)
        {
            // Digits request a fraction of maximum RPM; PID chooses the PWM duty.
            if(command == 'x')
            {
                readingRPM = 0;
                manualRPM = 0;
                startBallHold(0);
                printPending = 1;
            }
            else if(readingRPM != 0)
            {
                if(command >= '0' && command <= '9')
                {
                    parsedRPM = parsedRPM * 10 + (uint32_t)(command - '0');
                    if(parsedRPM > FAN_MAX_RPM) parsedRPM = FAN_MAX_RPM;
                }
                else if(command == '\n' || command == '\r')
                {
                    holdResult = 0;
                    setFanTargetRPM(parsedRPM);
                    readingRPM = 0;
                    manualRPM = 1;
                    lastManualCommand = readTimer2();
                    printPending = 1;
                }
                else
                {
                    readingRPM = 0;
                }
            }
            else if(command == 'r')
            {
                readingRPM = 1;
                parsedRPM = 0;
            }
            else if(command == 'b' || command == 'm' || command == 't')
            {
                manualRPM = 0;
                startBallHold(command == 'b' ? 3 : command == 'm' ? 2 : 1);
                printPending = 1;
            }
            else if(command >= '0' && command <= '9')
            {
                holdResult = 0;
                setFanTargetRPM((uint32_t)(command - '0') * FAN_MAX_RPM / 10);
                printPending = 1;
            }
            else if(command == 'f')
            {
                holdResult = 0;
                setFanTargetRPM(FAN_MAX_RPM);
                printPending = 1;
            }
            else if(command == '+')
            {
                holdResult = 0;
                setFanTargetRPM(readFanTargetRPM() + FAN_TEST_RPM_STEP);
            }
            else if(command == '-')
            {
                holdResult = 0;
                requestedRPM = readFanTargetRPM();
                if(requestedRPM <= FAN_MIN_RUNNING_RPM)
                {
                    setFanTargetRPM(0);
                }
                else
                {
                    setFanTargetRPM(requestedRPM - FAN_TEST_RPM_STEP);
                }
            }
        }

        now = readTimer2();
        if(manualRPM != 0 && now - lastManualCommand >= BALL_TEST_COMMAND_TIMEOUT_US)
        {
            setFanTargetRPM(0);
            manualRPM = 0;
        }
        if(now - previousBallTime >= SENSOR_CHECK_INTERVAL_US)
        {
            previousBallTime = now;
            ballTarget = updateBallFilter(readBallSensor());
            ballADC = readFilteredBallSensor();
            writeTargetLED(1, ballTarget == 1);
            writeTargetLED(2, ballTarget == 2);
            writeTargetLED(3, ballTarget == 3);
        }
        updateBallHold(now, ballADC, ballTarget);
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
            writeSerialText(" | Ball ADC: ");
            writeSerialNumber(ballADC);
            writeSerialText(" | Band: ");
            writeSerialNumber(ballTarget);
            writeSerialText(" | Time us: ");
            writeSerialNumber(now);
            writeSerialText(" | Hold: ");
            writeSerialNumber(holdTarget);
            writeSerialText(" | Result: ");
            writeSerialNumber(holdResult);
            writeSerialText(" | Accepted ms: ");
            writeSerialNumber(acceptedTime / 1000);
            writeSerialText("\r\n");
        }
        serviceSerialOutput();
    }
}
