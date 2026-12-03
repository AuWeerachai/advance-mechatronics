// headers for speaker, sensors and timer
#include "sounds.h"
#include "speaker.h"
#include "sensors.h"
#include "stm32f446xx_timer_mort.h"

// One step of a sound: a frequency (0 = silence) held for some milliseconds.
struct Step
{
    // tone in hz, 0 = quiet
    uint32_t frequency;
    // how long to hold it
    uint32_t ms;
};

// Fur Elise, first 9 notes: E5 D#5 E5 D#5 E5 B4 D5 C5 A4.
// Each note is followed by 30 ms of silence so repeated notes sound separate.
static const struct Step welcomeTune[] = {
    // note then a 30 ms gap, over and over
    {659, 170}, {0, 30}, {622, 170}, {0, 30}, {659, 170}, {0, 30},
    {622, 170}, {0, 30}, {659, 170}, {0, 30}, {494, 170}, {0, 30},
    {587, 170}, {0, 30}, {523, 170}, {0, 30}, {440, 570}, {0, 30},
    {0, 1000} // Pause before the tune repeats.
};

// Three beeps. Play the first 2 steps for 1 beep, 4 steps for 2 beeps, 6 for 3 beeps.
static const struct Step beeps[] = {
    // beep, gap, three times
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
    // alternating high/low pairs, 70 ms each
    {1000, 70}, {750, 70}, {900, 70}, {675, 70}, {810, 70}, {610, 70},
    {730, 70}, {550, 70}, {660, 70}, {495, 70}, {590, 70}, {445, 70},
    {530, 70}, {400, 70}, {480, 70}, {360, 70}, {0, 150},
    // two low blips then a pause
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
// upper adc limit for a valid ball reading
#define BALL_ADC_HIGH 3350

// what the speaker is doing right now
enum SoundMode
{
    // nothing playing
    SOUND_OFF,
    SOUND_TUNE,      // Playing a list of steps (welcome tune or beeps).
    SOUND_BALL_TONE  // Pitch follows the ball height.
};

// start silent
static enum SoundMode mode = SOUND_OFF;
static const struct Step * steps; // List being played.
// how many steps in the list
static uint32_t stepCount;
// which step we're on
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
// what we do once this tune ends
static enum AfterTune afterTune;
static uint32_t playsLeft;        // Times the current list still has to play (win/lose = 3).
#define END_TUNE_PLAYS 3          // Win and lose tunes each play this many times.

static int32_t filteredBall;      // Low-pass filtered ball ADC; 0 = no valid reading yet.
// last time we sampled the ball
static uint32_t lastBallTime;
// last ball distance, to skip repeat tones
static uint32_t lastDistance;

// start playing a list of steps
static void startSteps(const struct Step * list, uint32_t count, enum AfterTune after)
{
    // load the list, reset to step 0, set what's next
    steps = list;
    stepCount = count;
    stepIndex = 0;
    afterTune = after;
    // play once by default
    playsLeft = 1;
    // step timer starts now
    stepStartTime = readTimer2();
    // kick off the first note
    playTone(steps[0].frequency);
    // we're in tune mode now
    mode = SOUND_TUNE;
}

// loop the welcome tune
void startWelcomeTune(void)
{
    // welcome tune, repeat forever
    startSteps(welcomeTune, sizeof(welcomeTune) / sizeof(welcomeTune[0]), THEN_REPEAT);
}

// 3-2-1-go before the game
void startCountdownBeeps(void)
{
    // countdown then go silent
    startSteps(countdown, sizeof(countdown) / sizeof(countdown[0]), THEN_SILENT);
}

// win tune, then back to welcome
void startWinTune(void)
{
    // queue the win tune
    startSteps(winTune, sizeof(winTune) / sizeof(winTune[0]), THEN_WELCOME);
    // play it 3 times
    playsLeft = END_TUNE_PLAYS;
}

// lose tune, then back to welcome
void startLoseTune(void)
{
    // queue the lose tune
    startSteps(loseTune, sizeof(loseTune) / sizeof(loseTune[0]), THEN_WELCOME);
    // play it 3 times
    playsLeft = END_TUNE_PLAYS;
}

// beep 1-3 times based on which target led is lit
void startTargetBeeps(uint32_t led)
{
    uint32_t count = 4 - led; // LED 1 = 3 beeps, LED 2 = 2, LED 3 = 1.

    // bad led number, ignore
    if(led < 1 || led > 3)
    {
        // bail
        return;
    }
    // 2 steps per beep, then the ball tone
    startSteps(beeps, count * 2, THEN_BALL_TONE);
}

// shut everything up
void stopSounds(void)
{
    // no mode
    mode = SOUND_OFF;
    // speaker off
    stopSpeaker();
}

// switch to the ball height tone
static void startBallTone(void)
{
    // reset filter and last distance
    filteredBall = 0;
    lastDistance = 0;
    // start sampling from now
    lastBallTime = readTimer2();
    // quiet until we get a reading
    stopSpeaker();
    // ball tone mode on
    mode = SOUND_BALL_TONE;
}

// Convert a ball distance (mm) to a pitch (Hz).
static uint32_t distanceToTone(uint32_t distance)
{
    // start at the top pitch
    float tone = TONE_HIGH_HZ;
    // loop counter in mm
    uint32_t mm;

    // clamp to the tube range
    if(distance < BALL_NEAR_MM) distance = BALL_NEAR_MM;
    if(distance > BALL_FAR_MM) distance = BALL_FAR_MM;
    // step down once per mm below the top
    for(mm = BALL_NEAR_MM; mm < distance; mm++)
    {
        tone = tone * TONE_RATIO_PER_MM; // Lower the pitch one step per mm.
    }
    // back to whole hz
    return (uint32_t)tone;
}

// move through the tune steps on time
static void updateTune(uint32_t now)
{
    // still in the current step?
    if(now - stepStartTime < steps[stepIndex].ms * 1000)
    {
        return; // Current step is not finished.
    }
    // next step starts where this one ended, no drift
    stepStartTime = stepStartTime + steps[stepIndex].ms * 1000;
    // go to the next step
    stepIndex = stepIndex + 1;
    // hit the end of the list
    if(stepIndex >= stepCount)
    {
        // countdown: go quiet
        if(afterTune == THEN_SILENT)
        {
            stopSounds(); // Countdown done.
            // done
            return;
        }
        // target beeps: switch to the ball tone
        if(afterTune == THEN_BALL_TONE)
        {
            startBallTone(); // Beeps done: the tone now shows the ball height.
            // done
            return;
        }
        // win/lose: count down the replays
        if(afterTune == THEN_WELCOME)
        {
            // one play finished
            playsLeft = playsLeft - 1;
            // all plays done?
            if(playsLeft == 0)
            {
                startWelcomeTune(); // Win/lose tune played 3 times: back to the welcome tune.
                // done
                return;
            }
            stepIndex = 0; // Play the win/lose tune again.
            // restart from the first note
            playTone(steps[stepIndex].frequency);
            // done
            return;
        }
        stepIndex = 0; // THEN_REPEAT: loop the welcome tune.
    }
    // play the current step's note
    playTone(steps[stepIndex].frequency);
}

// make the pitch follow the ball height
static void updateBallTone(uint32_t now)
{
    // raw adc and distance in mm
    int32_t raw;
    uint32_t distance;

    // not 1 ms since the last update
    if(now - lastBallTime < 1000)
    {
        return; // Update once per millisecond.
    }
    // mark this update
    lastBallTime = now;

    // read the ball sensor
    raw = (int32_t)readBallSensor();
    // reading out of range?
    if(raw < BALL_ADC_LOW || raw > BALL_ADC_HIGH)
    {
        filteredBall = 0; // Ball out of sensor range: silent.
        // forget the last distance
        lastDistance = 0;
        // mute
        stopSpeaker();
        // bail
        return;
    }
    // filter not seeded yet
    if(filteredBall == 0)
    {
        filteredBall = raw; // First valid reading: start from it.
    }
    // Low-pass filter: move 1/8 of the way toward the new reading every 1 ms.
    filteredBall = filteredBall + (raw - filteredBall) / 8;

    // filtered adc to mm
    distance = calculateBallDistanceMm((uint32_t)filteredBall);
    if(distance != lastDistance) // Only recalculate the pitch when the ball moved.
    {
        // remember it
        lastDistance = distance;
        // set the pitch for this height
        playTone(distanceToTone(distance));
    }
}

// call every loop to keep sounds going
void updateSounds(void)
{
    // current time
    uint32_t now = readTimer2();

    // tune playing
    if(mode == SOUND_TUNE)
    {
        // advance it
        updateTune(now);
    }
    // ball tone mode
    else if(mode == SOUND_BALL_TONE)
    {
        // update the pitch
        updateBallTone(now);
    }
}
