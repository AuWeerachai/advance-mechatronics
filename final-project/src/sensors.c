#include "config_sensor.h"
#include "sensors.h"
#include "game_framework.h"
#include "stm32f446xx_interruptcontroller_mort.h"
#include "stm32f446xx_timer_mort.h"
#include "stm32f446xx_gpio_mort.h"
#include "stm32f446xx_adc_mort.h"
#include "stm32f446xx_dma_controller_mort.h"

static volatile uint16_t sensorReadings[3];  // DMA writes ball, hand, then lever
static uint32_t previousTachTime;            // Timer 2 time of last fan speed report, us

struct BallTargetFilter
{
    uint32_t inside;       // 1 = ball confirmed in this LED band
    uint32_t changeCount;  // consecutive samples on the other side of the band boundary
};

static struct BallTargetFilter ballTargets[3];          // top, middle, bottom
static uint32_t ballHistory[BALL_ADC_FILTER_SAMPLES];   // recent raw ADC samples
static uint32_t ballHistoryCount;                       // filled slots
static uint32_t ballHistoryIndex;                       // next slot to replace
static uint32_t filteredBallReading;                    // latest filtered ADC value

static uint32_t filterBallReading(uint32_t reading);
static uint32_t smoothBallReading(uint32_t reading);
static void filterBallTarget(uint32_t index, uint32_t reading, uint32_t minimum, uint32_t maximum);
static void initFanTachometer(void);

// set up the sensor pins and start ADC sampling and fan pulse timing
void initSensors(void)
{
    initGpioA3AsAnalog();                // PA3 (A0), ball Sharp
    initGpioF4AsAnalog();                // PF4, hand Sharp
    initGpioF5AsAnalog();                // PF5, pump lever
    initGpioC8AsInput();                 // PC8, clock START
    initGpioC9AsInput();                 // PC9, clock END
    initStartButtonPin();                // PF15 (D2), start button

    initDMA2Stream0(sensorReadings, 3);  // write one ADC reading per DMA slot
    initADC3();                          // set the ADC3 scan order
    startADC3();                         // start scanning into sensorReadings

    initFanTachometer();                 // set up PD12 when fan tach is enabled
}

// read the clock START sensor on PC8
uint32_t readClockStart(void)
{
    return readGpioC8();  // 1 = blocked, 0 = clear
}

// read the clock END sensor on PC9
uint32_t readClockEnd(void)
{
    return readGpioC9();  // 1 = blocked, 0 = clear
}

// read the start button on PF15
uint32_t readStartButton(void)
{
    return startButtonPinPressed();  // 1 = pressed (pin LOW), 0 = released
}

// read the pump lever on PF5
uint32_t readLeverSensor(void)
{
    return (uint32_t)sensorReadings[2];  // DMA slot 2, raw ADC counts
}

// convert hand ADC counts to cm using the measured distances
uint32_t calculateSharpDistanceCm(uint32_t reading)
{
    static const struct { uint32_t cm, adc; } points[] = {
        {20, SHARP_ADC_20_CM}, {26, SHARP_ADC_26_CM}, {30, SHARP_ADC_30_CM},
        {40, SHARP_ADC_40_CM}, {45, SHARP_ADC_45_CM}, {50, SHARP_ADC_50_CM},
        {55, SHARP_ADC_55_CM}, {60, SHARP_ADC_60_CM}, {65, SHARP_ADC_65_CM},
        {70, SHARP_ADC_70_CM}
    };

    if(reading < SHARP_ADC_MIN || reading > SHARP_ADC_MAX)                                               // # IF outside the hand calibration range
    {
        return 0;                                                                                        // 0 = out of range
    }

    if(reading >= points[0].adc)                                                                         // # IF at or above the 20 cm ADC reading
    {
        return points[0].cm;                                                                             // use the nearest mark
    }

    for(uint32_t i = 1; i < sizeof(points) / sizeof(points[0]); i++)
    {
        if(reading >= points[i].adc)                                                                     // # IF this pair brackets the reading
        {
            uint32_t adcSpan = points[i - 1].adc - points[i].adc;                                        // difference in ADC counts
            uint32_t cmSpan = points[i].cm - points[i - 1].cm;                                           // distance between the two marks, cm
            return points[i - 1].cm + ((points[i - 1].adc - reading) * cmSpan + adcSpan / 2) / adcSpan;  // interpolate and round to the nearest cm
        }
    }

    return SHARP_MAX_DISTANCE_CM;                                                                        // use the farthest mark for the remaining valid readings
}

// read the hand Sharp on PF4
uint32_t readHandSensor(void)
{
    return (uint32_t)sensorReadings[1];  // DMA slot 1, raw ADC counts
}


// read the ball Sharp on PA3 (A0)
uint32_t readBallSensor(void)
{
    return (uint32_t)sensorReadings[0];  // DMA slot 0, raw ADC counts
}


// smooth valid ball readings. if one is out of range, reset the filter and return that reading
static uint32_t filterBallReading(uint32_t reading)
{
    if(reading < BALL_ADC_MIN || reading > BALL_ADC_MAX)   // # IF the raw ADC is outside the ball calibration
    {
        ballHistoryCount = 0;
        ballHistoryIndex = 0;
        filteredBallReading = reading;                     // keep the bad reading so the target check returns 0
    }
    else
    {
        filteredBallReading = smoothBallReading(reading);  // add the valid reading to the smoothing window
    }

    return filteredBallReading;
}

// average recent ball readings, skipping the highest and lowest once there are at least 3
static uint32_t smoothBallReading(uint32_t reading)
{
    uint32_t i;
    uint32_t sum = 0;
    uint32_t minimum = reading;
    uint32_t maximum = reading;

    ballHistory[ballHistoryIndex] = reading;                        // replace the oldest sample once the buffer fills
    ballHistoryIndex = ballHistoryIndex + 1;

    if(ballHistoryIndex == BALL_ADC_FILTER_SAMPLES)                 // # IF the next slot is past the buffer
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

        if(ballHistory[i] < minimum)                                // # IF this is the lowest sample
        {
            minimum = ballHistory[i];
        }

        if(ballHistory[i] > maximum)                                // # IF this is the highest sample
        {
            maximum = ballHistory[i];
        }
    }

    if(ballHistoryCount >= 3)                                       // # IF there are at least 3 samples
    {
        return (sum - minimum - maximum) / (ballHistoryCount - 2);  // average the samples left after removing both extremes
    }
    return sum / ballHistoryCount;                                  // during startup, average the 1 or 2 samples available
}

// return the saved ball ADC reading so the game can calculate distance from the same sample
uint32_t readFilteredBallSensor(void)
{
    return filteredBallReading;
}

// convert a new ball reading to mm, check all 3 LED heights and return the confirmed LED for scoring
uint32_t updateGameBallFilter(uint32_t reading)
{
    static const uint32_t center[] = {BALL_TOP_DISTANCE_MM, BALL_MIDDLE_DISTANCE_MM, BALL_BOTTOM_DISTANCE_MM};
    uint32_t mm = calculateBallDistanceMm(filterBallReading(reading));                                        // smooth one ADC sample, then convert to mm

    for(uint32_t i = 0; i < 3; i++)                                                                           // check top, middle, then bottom
    {
        filterBallTarget(i, mm, center[i] - BALL_TARGET_TOLERANCE_MM, center[i] + BALL_TARGET_TOLERANCE_MM);  // accept distances within tolerance on either side of the LED
    }

    return readBallTarget();                                                                                  // 0 = none, 1 = top, 2 = middle, 3 = bottom
}

// return the LED number the ball is confirmed near, or 0 if none or the sensor reading is out of range
uint32_t readBallTarget(void)
{
    uint32_t i;

    if(filteredBallReading < BALL_ADC_MIN || filteredBallReading > BALL_ADC_MAX)  // # IF the filtered ADC is out of range
    {
        return 0;                                                                 // no target for this reading
    }

    for(i = 0; i < 3; i++)
    {
        if(ballTargets[i].inside != 0)                                            // # IF the ball is confirmed in this band
        {
            return i + 1;                                                         // 1 = top, 2 = middle, 3 = bottom
        }
    }

    return 0;                                                                     // no confirmed band
}

// for one LED, mark the ball inside after 3 readings in a row inside its range, or outside after 3 outside
static void filterBallTarget(uint32_t index, uint32_t reading, uint32_t minimum, uint32_t maximum)
{
    uint32_t inside;

    inside = reading >= minimum && reading <= maximum;                        // both band limits count as inside

    if(inside == ballTargets[index].inside)                                   // # IF the reading agrees with the confirmed state
    {
        ballTargets[index].changeCount = 0;                                   // cancel any pending change
    }
    else
    {
        ballTargets[index].changeCount = ballTargets[index].changeCount + 1;  // count one sample toward entry or exit

        if(ballTargets[index].changeCount >= BALL_TARGET_CONFIRM_SAMPLES)     // # IF enough consecutive samples confirm the change
        {
            ballTargets[index].inside = inside;                               // save the new inside or outside state
            ballTargets[index].changeCount = 0;
        }
    }
}


// empty the ball sample history and reset all three LED bands
void resetBallFilter(void)
{
    uint32_t i;

    ballHistoryCount = 0;                // discard previous samples
    ballHistoryIndex = 0;
    filteredBallReading = 0;             // no filtered reading yet

    for(i = 0; i < 3; i++)
    {
        ballTargets[i].inside = 0;       // start outside each band
        ballTargets[i].changeCount = 0;  // clear pending entry or exit
    }
}


// start fan speed timing and enable the tach input when configured
static void initFanTachometer(void)
{
    previousTachTime = readTimer2();  // save the start of the first reporting interval, us

    if(FAN_TACH_CONNECTED != 0)       // # IF the fan tach input is enabled
    {
        initGpioD12AsFanTachInput();  // PD12, fan pulse input
        initFanTachInterrupt();       // measure time between pulses on each accepted edge
    }
}

// check whether a new fan speed reading is due
void checkFanRPMEvent(void)
{
    uint32_t now;
    uint32_t elapsed;

    uint32_t period;
    uint32_t rpm;

    if(FAN_TACH_CONNECTED == 0)                                             // # IF the tach input is disabled
    {
        return;                                                             // skip the speed report
    }

    now = readTimer2();
    elapsed = now - previousTachTime;                                       // time since the last report, us

    if(elapsed < FAN_TACH_INTERVAL_US)                                      // # IF the reporting interval has not elapsed
    {
        return;                                                             // check again on the next pass
    }

    period = readFanTachPeriodUs();                                         // average time between pulses, us
    rpm = period ? 60000000 / FAN_TACH_PULSES_PER_REVOLUTION / period : 0;  // convert pulse period to RPM, 0 for missing or stale pulses

    if(queEvent(FAN_RPM_READY, rpm) != 0)                                   // # IF the queue accepts this RPM reading
    {
        previousTachTime = now;                                             // start the next interval here
    }
}
