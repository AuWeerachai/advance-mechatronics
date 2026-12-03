// headers for sensor config, events and the mort hw drivers
#include "config_sensor.h"
#include "sensors.h"
#include "game_framework.h"
#include "stm32f446xx_interruptcontroller_mort.h"
#include "stm32f446xx_timer_mort.h"
#include "stm32f446xx_gpio_mort.h"
#include "stm32f446xx_adc_mort.h"
#include "stm32f446xx_dma_controller_mort.h"

static volatile uint16_t sensorReadings[3];  // DMA updates ball, hand, then lever repeatedly.
// last time we checked the fan tach
static uint32_t previousTachTime;

// debounce state for one target band
struct BallTargetFilter
{
    // 1 if ball is confirmed in the band
    uint32_t inside;
    // how many samples in a row disagreed
    uint32_t changeCount;
};

// one filter per target: top, middle, bottom
static struct BallTargetFilter ballTargets[3];
// ring buffer of recent ball readings
static uint32_t ballHistory[BALL_ADC_FILTER_SAMPLES];
// how many samples are in the buffer so far
static uint32_t ballHistoryCount;
// where the next sample goes
static uint32_t ballHistoryIndex;
// latest smoothed ball reading
static uint32_t filteredBallReading;


// wipe the ball filter and target states
void resetBallFilter(void)
{
    // loop counter
    uint32_t i;
    // empty the history and the filtered value
    ballHistoryCount = 0;
    ballHistoryIndex = 0;
    filteredBallReading = 0;
    // clear every target's debounce state
    for(i = 0; i < 3; i++)
    {
        // not inside, nothing pending
        ballTargets[i].inside = 0;
        ballTargets[i].changeCount = 0;
    }
}

// debounce whether the reading is inside one target band
static void filterBallTarget(uint32_t index, uint32_t reading, uint32_t minimum, uint32_t maximum)
{
    // is this sample inside the band
    uint32_t inside;

    // Use the same ADC boundaries for entry and exit.
    inside = reading >= minimum && reading <= maximum;
    // matches confirmed state, so nothing to change
    if(inside == ballTargets[index].inside)
    {
        // reset the pending count
        ballTargets[index].changeCount = 0;
    }
    // sample disagrees with confirmed state
    else
    {
        // count one more disagreeing sample
        ballTargets[index].changeCount = ballTargets[index].changeCount + 1;
        // enough in a row, so flip the state
        if(ballTargets[index].changeCount >= BALL_TARGET_CONFIRM_SAMPLES)
        {
            // accept the new inside/outside state
            ballTargets[index].inside = inside;
            // start counting fresh
            ballTargets[index].changeCount = 0;
        }
    }
}

// which target the ball is in: 0 none, 1 top, 2 mid, 3 bottom
uint32_t readBallTarget(void)
{
    // loop counter
    uint32_t i;
    // bad reading, so no target
    if(filteredBallReading < BALL_ADC_MIN || filteredBallReading > BALL_ADC_MAX)
    {
        // out of range, count nothing
        return 0;
    }
    // check top first, then middle, then bottom
    for(i = 0; i < 3; i++)
    {
        // first confirmed band wins
        if(ballTargets[i].inside != 0)
        {
            return i + 1; // 1 = top, 2 = middle, 3 = bottom.
        }
    }
    return 0; // No confirmed target band.
}

// getter for the smoothed ball reading
uint32_t readFilteredBallSensor(void)
{
    // latest filtered value
    return filteredBallReading;
}

// trimmed mean: drop min and max, average the rest
static uint32_t smoothBallReading(uint32_t reading)
{
    // loop counter
    uint32_t i;
    // running total
    uint32_t sum = 0;
    // start min/max at the new sample
    uint32_t minimum = reading;
    uint32_t maximum = reading;

    // drop the new sample into the ring buffer
    ballHistory[ballHistoryIndex] = reading;
    // move to next slot
    ballHistoryIndex = ballHistoryIndex + 1;
    // wrap at the end of the buffer
    if(ballHistoryIndex == BALL_ADC_FILTER_SAMPLES)
    {
        // back to slot 0
        ballHistoryIndex = 0;
    }
    // buffer not full yet
    if(ballHistoryCount < BALL_ADC_FILTER_SAMPLES)
    {
        // one more valid sample
        ballHistoryCount = ballHistoryCount + 1;
    }
    // sum it up and find min and max
    for(i = 0; i < ballHistoryCount; i++)
    {
        // add to total
        sum = sum + ballHistory[i];
        // track the smallest
        if(ballHistory[i] < minimum) minimum = ballHistory[i];
        // track the biggest
        if(ballHistory[i] > maximum) maximum = ballHistory[i];
    }
    // enough samples to throw out the extremes
    if(ballHistoryCount >= 3)
    {
        // average without min and max
        return (sum - minimum - maximum) / (ballHistoryCount - 2);
    }
    return sum / ballHistoryCount; // Use only actual samples during startup.
}

// range check, then smooth one raw ball sample
static uint32_t filterBallReading(uint32_t reading)
{
    // Call once per 10 ms sample, not again when checking a timer deadline.
    if(reading < BALL_ADC_MIN || reading > BALL_ADC_MAX)
    {
        // An invalid sample scores no time and must not enter the smoothing window.
        ballHistoryCount = 0;
        // restart the buffer from scratch
        ballHistoryIndex = 0;
        // pass the bad value through so callers see it
        filteredBallReading = reading;
    }
    // good sample
    else
    {
        // run it through the trimmed mean
        filteredBallReading = smoothBallReading(reading);
    }
    // hand back the filtered value
    return filteredBallReading;
}

// filter raw ball adc and update the adc-based target bands
uint32_t updateBallFilter(uint32_t reading)
{
    // smooth the raw reading first
    reading = filterBallReading(reading);
    // top band in adc counts
    filterBallTarget(0, reading, BALL_TOP_ACCEPT_ADC_MIN, BALL_TOP_ACCEPT_ADC_MAX);
    // middle band
    filterBallTarget(1, reading, BALL_MIDDLE_ACCEPT_ADC_MIN, BALL_MIDDLE_ACCEPT_ADC_MAX);
    // bottom band
    filterBallTarget(2, reading, BALL_BOTTOM_ACCEPT_ADC_MIN, BALL_BOTTOM_ACCEPT_ADC_MAX);
    // report which target the ball is in
    return readBallTarget();
}

// forward decl, defined at the bottom
static void initFanTachometer(void);

// game version: filter, convert to mm, then check targets
uint32_t updateGameBallFilter(uint32_t reading)
{
    // Score physical LED heights using the replacement sensor calibration.
    static const uint32_t center[] = {BALL_TOP_DISTANCE_MM, BALL_MIDDLE_DISTANCE_MM, BALL_BOTTOM_DISTANCE_MM};
    // smoothed reading converted to mm
    uint32_t mm = calculateBallDistanceMm(filterBallReading(reading));
    // check each of the three targets
    for(uint32_t i = 0; i < 3; i++)
    {
        // inside if within tolerance of that led's height
        filterBallTarget(i, mm, center[i] - BALL_TARGET_TOLERANCE_MM, center[i] + BALL_TARGET_TOLERANCE_MM);
    }
    // report the confirmed target
    return readBallTarget();
}

// set up all sensor pins, adc + dma and the tach
void initSensors(void)
{
    // Configure the inputs and DMA destination before starting ADC conversion.
    initGpioA3AsAnalog();
    // hand sensor on PF4
    initGpioF4AsAnalog();
    // lever sensor on PF5
    initGpioF5AsAnalog();
    // clock arm START opto on PC8
    initGpioC8AsInput();
    // clock arm END opto on PC9
    initGpioC9AsInput();
    // start button pin
    initStartButtonPin();
    initDMA2Stream0(sensorReadings, 3); //equivalent to initDMA2Stream0(&sensorReadings[0], 3);
    // set up adc3 for the three channels
    initADC3();
    // kick off conversions
    startADC3();
    // tach timing + interrupt
    initFanTachometer();
}

// raw ball sensor value
uint32_t readBallSensor(void)
{
    return (uint32_t)sensorReadings[0];  // A0 / PA3: raw ball sensor reading, 0-4095.
}

// raw hand sensor value
uint32_t readHandSensor(void)
{
    return (uint32_t)sensorReadings[1];  // CN12 pin 38 / PF4: raw hand sensor reading, 0-4095.
}

// raw lever value
uint32_t readLeverSensor(void)
{
    return (uint32_t)sensorReadings[2];  // CN12 pin 36 / PF5: raw lever position, 0-4095.
}

// sharp ir adc to cm using the calibration table
uint32_t calculateSharpDistanceCm(uint32_t reading)
{
    // measured cm vs adc points, adc drops as distance grows
    static const struct { uint32_t cm, adc; } points[] = {
        {20, SHARP_ADC_20_CM}, {26, SHARP_ADC_26_CM}, {30, SHARP_ADC_30_CM},
        {40, SHARP_ADC_40_CM}, {45, SHARP_ADC_45_CM}, {50, SHARP_ADC_50_CM},
        {55, SHARP_ADC_55_CM}, {60, SHARP_ADC_60_CM}, {65, SHARP_ADC_65_CM},
        {70, SHARP_ADC_70_CM}
    };
    // out of range, call it 0
    if(reading < SHARP_ADC_MIN || reading > SHARP_ADC_MAX) return 0;
    // 20 cm or closer, clamp to 20
    if(reading >= points[0].adc) return points[0].cm;

    // Interpolate between the two nearest measurements, rounding to whole cm.
    for(uint32_t i = 1; i < sizeof(points) / sizeof(points[0]); i++)
    {
        // found the pair this reading sits between
        if(reading >= points[i].adc)
        {
            // adc gap between the two points
            uint32_t adcSpan = points[i - 1].adc - points[i].adc;
            // cm gap between the two points
            uint32_t cmSpan = points[i].cm - points[i - 1].cm;
            // linear interp with rounding
            return points[i - 1].cm + ((points[i - 1].adc - reading) * cmSpan + adcSpan / 2) / adcSpan;
        }
    }
    // past the last point, return max distance
    return SHARP_MAX_DISTANCE_CM;
}


// clock arm start opto
uint32_t readClockStart(void)
{
    return readGpioC8();  // CN8 pin 2 / PC8: START, 0 = clear, 1 = blocked.
}

// clock arm end opto
uint32_t readClockEnd(void)
{
    return readGpioC9();  // CN8 pin 4 / PC9: END, 0 = clear, 1 = blocked.
}

// start button state
uint32_t readStartButton(void)
{
    // 1 if the start button is pressed
    return startButtonPinPressed();
}

// Fan tachometer: interrupt pulse count converted to RPM.
static void initFanTachometer(void)
{
    // remember when we started timing
    previousTachTime = readTimer2();
    // only set up tach hw if it's actually wired
    if(FAN_TACH_CONNECTED != 0)
    {
        // PD12 as the tach input
        initGpioD12AsFanTachInput();
        // interrupt that measures pulse period
        initFanTachInterrupt();
    }
}

// every tach interval, post the fan rpm as an event
void checkFanRPMEvent(void)
{
    // timing + rpm scratch vars
    uint32_t now;
    uint32_t elapsed;
    uint32_t period;
    uint32_t rpm;

    // no tach wired, nothing to do
    if(FAN_TACH_CONNECTED == 0)
    {
        // bail early
        return;
    }
    // current time in us
    now = readTimer2();
    // time since last rpm event
    elapsed = now - previousTachTime;
    // too soon, wait
    if(elapsed < FAN_TACH_INTERVAL_US)
    {
        // check again later
        return;
    }

    // latest pulse period from the interrupt
    period = readFanTachPeriodUs();
    // period to rpm, 0 if no pulses yet
    rpm = period ? 60000000U / FAN_TACH_PULSES_PER_REVOLUTION / period : 0;
    // only advance the timer if the event got queued
    if(queEvent(FAN_RPM_READY, rpm) != 0)
    {
        // queued, so reset the interval
        previousTachTime = now;
    }
}
