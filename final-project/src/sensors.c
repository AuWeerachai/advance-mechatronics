#include "config_sensor.h"
#include "sensors.h"
#include "game_framework.h"
#include "stm32f446xx_interruptcontroller_mort.h"
#include "stm32f446xx_timer_mort.h"
#include "stm32f446xx_gpio_mort.h"
#include "stm32f446xx_adc_mort.h"
#include "stm32f446xx_dma_controller_mort.h"

static volatile uint16_t sensorReadings[3];  // DMA updates ball, hand, then lever repeatedly.
static uint32_t previousTachTime;

struct BallTargetFilter
{
    uint32_t inside;
    uint32_t changeCount;
};

static struct BallTargetFilter ballTargets[3];
static uint32_t ballHistory[BALL_ADC_FILTER_SAMPLES];
static uint32_t ballHistoryCount;
static uint32_t ballHistoryIndex;
static uint32_t filteredBallReading;


void resetBallFilter(void)
{
    uint32_t i;
    ballHistoryCount = 0;
    ballHistoryIndex = 0;
    filteredBallReading = 0;
    for(i = 0; i < 3; i++)
    {
        ballTargets[i].inside = 0;
        ballTargets[i].changeCount = 0;
    }
}

static void filterBallTarget(uint32_t index, uint32_t reading, uint32_t minimum, uint32_t maximum)
{
    uint32_t inside;

    // Use the same ADC boundaries for entry and exit.
    inside = reading >= minimum && reading <= maximum;
    if(inside == ballTargets[index].inside)
    {
        ballTargets[index].changeCount = 0;
    }
    else
    {
        ballTargets[index].changeCount = ballTargets[index].changeCount + 1;
        if(ballTargets[index].changeCount >= BALL_TARGET_CONFIRM_SAMPLES)
        {
            ballTargets[index].inside = inside;
            ballTargets[index].changeCount = 0;
        }
    }
}

uint32_t readBallTarget(void)
{
    uint32_t i;
    if(filteredBallReading < BALL_ADC_MIN || filteredBallReading > BALL_ADC_MAX)
    {
        return 0;
    }
    for(i = 0; i < 3; i++)
    {
        if(ballTargets[i].inside != 0)
        {
            return i + 1; // 1 = top, 2 = middle, 3 = bottom.
        }
    }
    return 0; // No confirmed target band.
}

uint32_t readFilteredBallSensor(void)
{
    return filteredBallReading;
}

static uint32_t smoothBallReading(uint32_t reading)
{
    uint32_t i;
    uint32_t sum = 0;
    uint32_t minimum = reading;
    uint32_t maximum = reading;

    ballHistory[ballHistoryIndex] = reading;
    ballHistoryIndex = ballHistoryIndex + 1;
    if(ballHistoryIndex == BALL_ADC_FILTER_SAMPLES)
    {
        ballHistoryIndex = 0;
    }
    if(ballHistoryCount < BALL_ADC_FILTER_SAMPLES)
    {
        ballHistoryCount = ballHistoryCount + 1;
    }
    for(i = 0; i < ballHistoryCount; i++)
    {
        sum = sum + ballHistory[i];
        if(ballHistory[i] < minimum) minimum = ballHistory[i];
        if(ballHistory[i] > maximum) maximum = ballHistory[i];
    }
    if(ballHistoryCount >= 3)
    {
        return (sum - minimum - maximum) / (ballHistoryCount - 2);
    }
    return sum / ballHistoryCount; // Use only actual samples during startup.
}

static uint32_t filterBallReading(uint32_t reading)
{
    // Call once per 10 ms sample, not again when checking a timer deadline.
    if(reading < BALL_ADC_MIN || reading > BALL_ADC_MAX)
    {
        // An invalid sample scores no time and must not enter the smoothing window.
        ballHistoryCount = 0;
        ballHistoryIndex = 0;
        filteredBallReading = reading;
    }
    else
    {
        filteredBallReading = smoothBallReading(reading);
    }
    return filteredBallReading;
}

uint32_t updateBallFilter(uint32_t reading)
{
    reading = filterBallReading(reading);
    filterBallTarget(0, reading, BALL_TOP_ACCEPT_ADC_MIN, BALL_TOP_ACCEPT_ADC_MAX);
    filterBallTarget(1, reading, BALL_MIDDLE_ACCEPT_ADC_MIN, BALL_MIDDLE_ACCEPT_ADC_MAX);
    filterBallTarget(2, reading, BALL_BOTTOM_ACCEPT_ADC_MIN, BALL_BOTTOM_ACCEPT_ADC_MAX);
    return readBallTarget();
}

static void initFanTachometer(void);

uint32_t updateGameBallFilter(uint32_t reading)
{
    // Score physical LED heights using the replacement sensor calibration.
    static const uint32_t center[] = {BALL_TOP_DISTANCE_MM, BALL_MIDDLE_DISTANCE_MM, BALL_BOTTOM_DISTANCE_MM};
    uint32_t mm = calculateBallDistanceMm(filterBallReading(reading));
    for(uint32_t i = 0; i < 3; i++)
    {
        filterBallTarget(i, mm, center[i] - BALL_TARGET_TOLERANCE_MM, center[i] + BALL_TARGET_TOLERANCE_MM);
    }
    return readBallTarget();
}

void initSensors(void)
{
    // Configure the inputs and DMA destination before starting ADC conversion.
    initGpioA3AsAnalog();
    initGpioF4AsAnalog();
    initGpioF5AsAnalog();
    initGpioC8AsInput();
    initGpioC9AsInput();
    initStartButtonPin();
    initDMA2Stream0(sensorReadings, 3); //equivalent to initDMA2Stream0(&sensorReadings[0], 3);
    initADC3();
    startADC3();
    initFanTachometer();
}

uint32_t readBallSensor(void)
{
    return (uint32_t)sensorReadings[0];  // A0 / PA3: raw ball sensor reading, 0-4095.
}

uint32_t readHandSensor(void)
{
    return (uint32_t)sensorReadings[1];  // CN12 pin 38 / PF4: raw hand sensor reading, 0-4095.
}

uint32_t readLeverSensor(void)
{
    return (uint32_t)sensorReadings[2];  // CN12 pin 36 / PF5: raw lever position, 0-4095.
}

uint32_t calculateSharpDistanceCm(uint32_t reading)
{
    static const struct { uint32_t cm, adc; } points[] = {
        {20, SHARP_ADC_20_CM}, {26, SHARP_ADC_26_CM}, {30, SHARP_ADC_30_CM},
        {40, SHARP_ADC_40_CM}, {45, SHARP_ADC_45_CM}, {50, SHARP_ADC_50_CM},
        {55, SHARP_ADC_55_CM}, {60, SHARP_ADC_60_CM}, {65, SHARP_ADC_65_CM},
        {70, SHARP_ADC_70_CM}
    };
    if(reading < SHARP_ADC_MIN || reading > SHARP_ADC_MAX) return 0;
    if(reading >= points[0].adc) return points[0].cm;

    // Interpolate between the two nearest measurements, rounding to whole cm.
    for(uint32_t i = 1; i < sizeof(points) / sizeof(points[0]); i++)
    {
        if(reading >= points[i].adc)
        {
            uint32_t adcSpan = points[i - 1].adc - points[i].adc;
            uint32_t cmSpan = points[i].cm - points[i - 1].cm;
            return points[i - 1].cm + ((points[i - 1].adc - reading) * cmSpan + adcSpan / 2) / adcSpan;
        }
    }
    return SHARP_MAX_DISTANCE_CM;
}


uint32_t readClockStart(void)
{
    return readGpioC8();  // CN8 pin 2 / PC8: START, 0 = clear, 1 = blocked.
}

uint32_t readClockEnd(void)
{
    return readGpioC9();  // CN8 pin 4 / PC9: END, 0 = clear, 1 = blocked.
}

uint32_t readStartButton(void)
{
    return startButtonPinPressed();
}

// Fan tachometer: interrupt pulse count converted to RPM.
static void initFanTachometer(void)
{
    previousTachTime = readTimer2();
    if(FAN_TACH_CONNECTED != 0)
    {
        initGpioD12AsFanTachInput();
        initFanTachInterrupt();
    }
}

void checkFanRPMEvent(void)
{
    uint32_t now;
    uint32_t elapsed;
    uint32_t period;
    uint32_t rpm;

    if(FAN_TACH_CONNECTED == 0)
    {
        return;
    }
    now = readTimer2();
    elapsed = now - previousTachTime;
    if(elapsed < FAN_TACH_INTERVAL_US)
    {
        return;
    }

    period = readFanTachPeriodUs();
    rpm = period ? 60000000U / FAN_TACH_PULSES_PER_REVOLUTION / period : 0;
    if(queEvent(FAN_RPM_READY, rpm) != 0)
    {
        previousTachTime = now;
    }
}
