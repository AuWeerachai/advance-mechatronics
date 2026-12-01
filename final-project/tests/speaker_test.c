// Speaker test:
// 1. On reset, loop the first 9 notes of Fur Elise until the red START button is pressed.
// 2. Then repeat for each target LED (top, middle, bottom):
//    - light the LED and beep its code: top = 3 beeps, middle = 2, bottom = 1
//    - for 5 seconds, play a tone whose pitch follows the ball height
//      (ball far from the sensor = low tone, ball close = high tone).
#include "led.h"
#include "motor.h"
#include "sensors.h"
#include "speaker.h"
#include "stm32f446xx_timer_mort.h"

// Ball height -> pitch.
#define BALL_NEAR_MM 175   // Top of the tube -> highest tone.
#define BALL_FAR_MM 685    // Bottom of the tube -> lowest tone.
#define TONE_HIGH_HZ 3000  // Tone with the ball at the top.
// Pitch drops by the same ratio for every mm the ball moves down, so every cm sounds
// like the same musical step. 0.99335^510 mm = 1/30, so the bottom tone is 100 Hz.
#define TONE_RATIO_PER_MM 0.99335f

// Ball sensor ADC limits (outside these the reading is not valid).
#define BALL_ADC_LOW 1200
#define BALL_ADC_HIGH 3350

// Target LED beeps.
#define BEEP_HZ 1500
#define BEEP_ON_MS 130
#define BEEP_OFF_MS 100

static void waitMs(uint32_t ms)
{
    delayMicroseconds(ms * 1000);
}

// Wait, checking the red START button every 1 ms. Returns 1 as soon as it is pressed.
static uint32_t waitMsOrButton(uint32_t ms)
{
    uint32_t i;

    for(i = 0; i < ms; i++)
    {
        if(readStartButton() == 1)
        {
            return 1;
        }
        waitMs(1);
    }
    return 0;
}

// Loop the first 9 notes of Fur Elise until the red button is pressed.
static void playWelcomeTune(void)
{
    // Fur Elise: E5 D#5 E5 D#5 E5 B4 D5 C5 A4
    uint32_t notes[9] = {659, 622, 659, 622, 659, 494, 587, 523, 440};
    uint32_t lengths[9] = {200, 200, 200, 200, 200, 200, 200, 200, 600}; // ms
    uint32_t i;

    while(1)
    {
        for(i = 0; i < 9; i++)
        {
            playTone(notes[i]);
            if(waitMsOrButton(lengths[i] - 30)) break;
            stopSpeaker();
            if(waitMsOrButton(30)) break; // Short silence so repeated notes sound separate.
        }
        if(i < 9) break;                  // Button pressed during the tune.
        if(waitMsOrButton(1000)) break;   // Pause between repeats.
    }
    stopSpeaker();
}

// LED 1 (top) = 3 beeps, LED 2 (middle) = 2 beeps, LED 3 (bottom) = 1 beep.
static void beepTargetLED(uint32_t led)
{
    uint32_t beeps = 4 - led;
    uint32_t i;

    for(i = 0; i < beeps; i++)
    {
        playTone(BEEP_HZ);
        waitMs(BEEP_ON_MS);
        stopSpeaker();
        waitMs(BEEP_OFF_MS);
    }
}

// Convert a ball distance (mm) to a pitch (Hz).
static uint32_t distanceToTone(uint32_t distance)
{
    float tone = TONE_HIGH_HZ;
    uint32_t mm;

    if(distance < BALL_NEAR_MM) distance = BALL_NEAR_MM;
    if(distance > BALL_FAR_MM) distance = BALL_FAR_MM;
    for(mm = BALL_NEAR_MM; mm < distance; mm++)
    {
        tone = tone * TONE_RATIO_PER_MM; // Lower the pitch one step per mm.
    }
    return (uint32_t)tone;
}

// Play the ball-height tone for the given time. Updates every 1 ms.
static void playBallTone(uint32_t ms)
{
    int32_t filtered = 0; // Low-pass filtered ADC reading; 0 = no valid reading yet.
    int32_t raw;
    uint32_t i;

    for(i = 0; i < ms; i++)
    {
        raw = (int32_t)readBallSensor();
        if(raw < BALL_ADC_LOW || raw > BALL_ADC_HIGH)
        {
            filtered = 0;   // Ball out of sensor range: go silent.
            stopSpeaker();
        }
        else
        {
            if(filtered == 0)
            {
                filtered = raw; // First valid reading: start from it.
            }
            // Low-pass filter: move 1/8 of the way toward the new reading each 1 ms.
            filtered = filtered + (raw - filtered) / 8;
            playTone(distanceToTone(calculateBallDistanceMm((uint32_t)filtered)));
        }
        waitMs(1);
    }
    stopSpeaker();
}

int main(void)
{
    uint32_t led;

    initTimer2();
    initFan();   // Fan OFF.
    initMotor(); // Motor OFF.
    initTargetLEDs();
    initSensors();
    initSpeaker();

    playWelcomeTune();
    waitMs(500);

    while(1)
    {
        for(led = 1; led <= 3; led++)
        {
            writeTargetLED(led, 1);
            beepTargetLED(led);
            waitMs(300);
            playBallTone(5000);
            writeTargetLED(led, 0);
        }
    }
}
