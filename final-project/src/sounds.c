#include "sounds.h"
#include "speaker.h"
#include "sensors.h"
#include "stm32f446xx_timer_mort.h"

// One step of a sound: a frequency (0 = silence) held for some milliseconds.
struct Step
{
    uint32_t frequency;
    uint32_t ms;
};

// Fur Elise, first 9 notes: E5 D#5 E5 D#5 E5 B4 D5 C5 A4.
// Each note is followed by 30 ms of silence so repeated notes sound separate.
static const struct Step welcomeTune[] = {
    {659, 170}, {0, 30}, {622, 170}, {0, 30}, {659, 170}, {0, 30},
    {622, 170}, {0, 30}, {659, 170}, {0, 30}, {494, 170}, {0, 30},
    {587, 170}, {0, 30}, {523, 170}, {0, 30}, {440, 570}, {0, 30},
    {0, 1000} // Pause before the tune repeats.
};

// Three beeps. Play the first 2 steps for 1 beep, 4 steps for 2 beeps, 6 for 3 beeps.
static const struct Step beeps[] = {
    {1500, 130}, {0, 100}, {1500, 130}, {0, 100}, {1500, 130}, {0, 100}
};

// Countdown after START: 3 beeps, 1 second apart ("3, 2, 1"), then a higher, longer
// "go" beep. The game starts when the go beep ends (3.5 s, FAN_COUNTDOWN_US).
static const struct Step countdown[] = {
    {1000, 200}, {0, 800},  // 3
    {1000, 200}, {0, 800},  // 2
    {1000, 200}, {0, 800},  // 1
    {1500, 500}             // Go!
};

// Win: rising "ta-da" C5 E5 G5 C6, last note held.
static const struct Step winTune[] = {
    {523, 150}, {0, 30},  // C5
    {659, 150}, {0, 30},  // E5
    {784, 150}, {0, 30},  // G5
    {1047, 600},          // C6 (held)
    {0, 400}              // Pause before the next play.
};

// Lose: a warble that alternates high and low while sliding down, then two low blips.
static const struct Step loseTune[] = {
    {1000, 70}, {750, 70}, {900, 70}, {675, 70}, {810, 70}, {610, 70},
    {730, 70}, {550, 70}, {660, 70}, {495, 70}, {590, 70}, {445, 70},
    {530, 70}, {400, 70}, {480, 70}, {360, 70}, {0, 150},
    {200, 120}, {0, 80}, {200, 120}, {0, 400}
};

// Ball height -> pitch.
#define BALL_NEAR_MM 175   // Top of the tube -> highest tone.
#define BALL_FAR_MM 685    // Bottom of the tube -> lowest tone.
#define TONE_HIGH_HZ 3000  // Tone with the ball at the top.
// Pitch drops by the same ratio for every mm the ball moves down, so every cm sounds
// like the same musical step. 0.99335^510 mm = 1/30, so the bottom tone is 100 Hz.
#define TONE_RATIO_PER_MM 0.99335f
#define BALL_ADC_LOW 1200  // Ball sensor readings outside these limits are not valid.
#define BALL_ADC_HIGH 3350

enum SoundMode
{
    SOUND_OFF,
    SOUND_TUNE,      // Playing a list of steps (welcome tune or beeps).
    SOUND_BALL_TONE  // Pitch follows the ball height.
};

static enum SoundMode mode = SOUND_OFF;
static const struct Step * steps; // List being played.
static uint32_t stepCount;
static uint32_t stepIndex;
static uint32_t stepStartTime;    // Timer 2 time (us) when the current step began.

// What to play when a list of steps finishes.
enum AfterTune
{
    THEN_REPEAT,     // Loop the same list (welcome tune).
    THEN_BALL_TONE,  // Switch to the ball-height tone (after target beeps).
    THEN_WELCOME,    // Go back to the welcome tune (after win/lose).
    THEN_SILENT      // Stop (after the countdown; the game then starts its own sounds).
};
static enum AfterTune afterTune;
static uint32_t playsLeft;        // Times the current list still has to play (win/lose = 3).
#define END_TUNE_PLAYS 3          // Win and lose tunes each play this many times.

static int32_t filteredBall;      // Low-pass filtered ball ADC; 0 = no valid reading yet.
static uint32_t lastBallTime;
static uint32_t lastDistance;

static void startSteps(const struct Step * list, uint32_t count, enum AfterTune after)
{
    steps = list;
    stepCount = count;
    stepIndex = 0;
    afterTune = after;
    playsLeft = 1;
    stepStartTime = readTimer2();
    playTone(steps[0].frequency);
    mode = SOUND_TUNE;
}

void startWelcomeTune(void)
{
    startSteps(welcomeTune, sizeof(welcomeTune) / sizeof(welcomeTune[0]), THEN_REPEAT);
}

void startCountdownBeeps(void)
{
    startSteps(countdown, sizeof(countdown) / sizeof(countdown[0]), THEN_SILENT);
}

void startWinTune(void)
{
    startSteps(winTune, sizeof(winTune) / sizeof(winTune[0]), THEN_WELCOME);
    playsLeft = END_TUNE_PLAYS;
}

void startLoseTune(void)
{
    startSteps(loseTune, sizeof(loseTune) / sizeof(loseTune[0]), THEN_WELCOME);
    playsLeft = END_TUNE_PLAYS;
}

void startTargetBeeps(uint32_t led)
{
    uint32_t count = 4 - led; // LED 1 = 3 beeps, LED 2 = 2, LED 3 = 1.

    if(led < 1 || led > 3)
    {
        return;
    }
    startSteps(beeps, count * 2, THEN_BALL_TONE);
}

void stopSounds(void)
{
    mode = SOUND_OFF;
    stopSpeaker();
}

static void startBallTone(void)
{
    filteredBall = 0;
    lastDistance = 0;
    lastBallTime = readTimer2();
    stopSpeaker();
    mode = SOUND_BALL_TONE;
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

static void updateTune(uint32_t now)
{
    if(now - stepStartTime < steps[stepIndex].ms * 1000)
    {
        return; // Current step is not finished.
    }
    stepStartTime = stepStartTime + steps[stepIndex].ms * 1000;
    stepIndex = stepIndex + 1;
    if(stepIndex >= stepCount)
    {
        if(afterTune == THEN_SILENT)
        {
            stopSounds(); // Countdown done.
            return;
        }
        if(afterTune == THEN_BALL_TONE)
        {
            startBallTone(); // Beeps done: the tone now shows the ball height.
            return;
        }
        if(afterTune == THEN_WELCOME)
        {
            playsLeft = playsLeft - 1;
            if(playsLeft == 0)
            {
                startWelcomeTune(); // Win/lose tune played 3 times: back to the welcome tune.
                return;
            }
            stepIndex = 0; // Play the win/lose tune again.
            playTone(steps[stepIndex].frequency);
            return;
        }
        stepIndex = 0; // THEN_REPEAT: loop the welcome tune.
    }
    playTone(steps[stepIndex].frequency);
}

static void updateBallTone(uint32_t now)
{
    int32_t raw;
    uint32_t distance;

    if(now - lastBallTime < 1000)
    {
        return; // Update once per millisecond.
    }
    lastBallTime = now;

    raw = (int32_t)readBallSensor();
    if(raw < BALL_ADC_LOW || raw > BALL_ADC_HIGH)
    {
        filteredBall = 0; // Ball out of sensor range: silent.
        lastDistance = 0;
        stopSpeaker();
        return;
    }
    if(filteredBall == 0)
    {
        filteredBall = raw; // First valid reading: start from it.
    }
    // Low-pass filter: move 1/8 of the way toward the new reading every 1 ms.
    filteredBall = filteredBall + (raw - filteredBall) / 8;

    distance = calculateBallDistanceMm((uint32_t)filteredBall);
    if(distance != lastDistance) // Only recalculate the pitch when the ball moved.
    {
        lastDistance = distance;
        playTone(distanceToTone(distance));
    }
}

void updateSounds(void)
{
    uint32_t now = readTimer2();

    if(mode == SOUND_TUNE)
    {
        updateTune(now);
    }
    else if(mode == SOUND_BALL_TONE)
    {
        updateBallTone(now);
    }
}
