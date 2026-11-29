#include "config_sensor.h"
#include "sensors.h"
#include "game_framework.h"
#include "stm32f446xx_interruptcontroller_mort.h"
#include "stm32f446xx_timer_mort.h"
#include "stm32f446xx_gpio_mort.h"
#include "stm32f446xx_adc_mort.h"
#include "stm32f446xx_dma_controller_mort.h"

static volatile uint16_t sensorReadings[3];  // DMA updates ball, hand, then lever repeatedly.
static uint32_t previousTachCount;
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

uint32_t updateBallFilter(uint32_t reading)
{
    // Call once per 10 ms sample, not again when checking a timer deadline.
    filteredBallReading = smoothBallReading(reading);
    reading = filteredBallReading;
    filterBallTarget(0, reading, BALL_TOP_ACCEPT_ADC_MIN, BALL_TOP_ACCEPT_ADC_MAX);
    filterBallTarget(1, reading, BALL_MIDDLE_ACCEPT_ADC_MIN, BALL_MIDDLE_ACCEPT_ADC_MAX);
    filterBallTarget(2, reading, BALL_BOTTOM_ACCEPT_ADC_MIN, BALL_BOTTOM_ACCEPT_ADC_MAX);
    return readBallTarget();
}

static void initFanTachometer(void);

void initSensors(void)
{
    // Configure the inputs and DMA destination before starting ADC conversion.
    initGpioA3AsAnalog();
    initGpioC0AsAnalog();
    initGpioF7AsAnalog();
    initGpioC8AsInput();
    initGpioC9AsInput();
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
    return (uint32_t)sensorReadings[1];  // A1 / PC0: raw hand sensor reading, 0-4095.
}

uint32_t readLeverSensor(void)
{
    return (uint32_t)sensorReadings[2];  // CN11 pin 11 / PF7: raw lever position, 0-4095.
}

uint32_t calculateBallDistanceMm(uint32_t reading)
{
    int32_t distance;

    // Use signed arithmetic: readings above the top point give a smaller distance.
    // Extend each end segment rather than reject readings or clamp to a target.
    if(reading >= BALL_MIDDLE_ADC)
    {
        distance = (int32_t)BALL_TOP_DISTANCE_MM
                 + ((int32_t)BALL_TOP_ADC - (int32_t)reading)
                 * (int32_t)(BALL_MIDDLE_DISTANCE_MM - BALL_TOP_DISTANCE_MM)
                 / (int32_t)(BALL_TOP_ADC - BALL_MIDDLE_ADC);
    }
    else
    {
        distance = (int32_t)BALL_MIDDLE_DISTANCE_MM
                 + ((int32_t)BALL_MIDDLE_ADC - (int32_t)reading)
                 * (int32_t)(BALL_BOTTOM_DISTANCE_MM - BALL_MIDDLE_DISTANCE_MM)
                 / (int32_t)(BALL_MIDDLE_ADC - BALL_BOTTOM_ADC);
    }
    if(distance < 0)
    {
        distance = 0; // A distance cannot be negative.
    }
    return (uint32_t)distance;
}


uint32_t calculateSharpDistanceCm(uint32_t reading)
{
    // Hand calibration assumes the hand is physically at least 20 cm away.
    if(reading < SHARP_ADC_MIN || reading > SHARP_ADC_MAX)
    {
        return 0;
    }
    if(reading >= SHARP_ADC_20_CM)
    {
        return 20;
    }

    // Interpolate between the two surrounding measured points, using whole cm.
    // Distance = near distance + ADC drop * distance span / ADC span.
    if(reading >= SHARP_ADC_30_CM)
    {
        return 20 + (SHARP_ADC_20_CM - reading) * 10 / (SHARP_ADC_20_CM - SHARP_ADC_30_CM);
    }
    if(reading >= SHARP_ADC_40_CM)
    {
        return 30 + (SHARP_ADC_30_CM - reading) * 10 / (SHARP_ADC_30_CM - SHARP_ADC_40_CM);
    }
    if(reading >= SHARP_ADC_45_CM)
    {
        return 40 + (SHARP_ADC_40_CM - reading) * 5 / (SHARP_ADC_40_CM - SHARP_ADC_45_CM);
    }
    if(reading >= SHARP_ADC_50_CM)
    {
        return 45 + (SHARP_ADC_45_CM - reading) * 5 / (SHARP_ADC_45_CM - SHARP_ADC_50_CM);
    }
    if(reading >= SHARP_ADC_55_CM)
    {
        return 50 + (SHARP_ADC_50_CM - reading) * 5 / (SHARP_ADC_50_CM - SHARP_ADC_55_CM);
    }
    if(reading >= SHARP_ADC_60_CM)
    {
        return 55 + (SHARP_ADC_55_CM - reading) * 5 / (SHARP_ADC_55_CM - SHARP_ADC_60_CM);
    }
    if(reading >= SHARP_ADC_65_CM)
    {
        return 60 + (SHARP_ADC_60_CM - reading) * 5 / (SHARP_ADC_60_CM - SHARP_ADC_65_CM);
    }
    if(reading >= SHARP_ADC_70_CM)
    {
        return 65 + (SHARP_ADC_65_CM - reading) * 5 / (SHARP_ADC_65_CM - SHARP_ADC_70_CM);
    }
    return 70; // Include the low end of the measured 70 cm reading range.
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
    // Adafruit 1190: normally-open switch, separate from the button's LED.
    // Planned connection: switch to GND, GPIO with a 3.3 V pull-up (pressed = LOW).
    // TODO: initialize/read the assigned GPIO after the hardware team confirms its pin.
    return 0; // Pin unassigned: report released, so it cannot accidentally start a game.
}

// Fan tachometer: interrupt pulse count converted to RPM.
static void initFanTachometer(void)
{
    previousTachCount = 0;
    previousTachTime = readTimer2();
    if(FAN_TACH_CONNECTED != 0)
    {
        initGpioD12AsFanTachInput();
        initFanTachInterrupt();
        previousTachCount = readFanTachPulses();
    }
}

void checkFanRPMEvent(void)
{
    uint32_t now;
    uint32_t elapsed;
    uint32_t count;
    uint32_t pulses;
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

    count = readFanTachPulses();
    pulses = (count - previousTachCount) & (uint32_t)0xFFFF; // The interrupt pulse count wraps after 65535.
    // RPM = pulses / pulses-per-revolution / elapsed seconds * 60.
    // Use whole milliseconds: even 65535 pulses * 60000 fits in uint32_t.
    // This uses the MCU's 32-bit division, without a 64-bit division library.
    rpm = pulses * 60000U / (elapsed / 1000U) / FAN_TACH_PULSES_PER_REVOLUTION;
    if(queEvent(FAN_RPM_READY, rpm) != 0)
    {
        previousTachCount = count;
        previousTachTime = now;
    }
}
