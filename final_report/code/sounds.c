#include "sounds.h"
#include "speaker.h"
#include "sensors.h"
#include "stm32f446xx_timer_mort.h"

// sounding config
#define BALL_NEAR_MM 175            // nearest distance for the ball tone
#define BALL_FAR_MM 685             // farthest distance for the ball tone
#define TONE_HIGH_HZ 3000           // pitch at the top
#define TONE_RATIO_PER_MM 0.99335f  // multiply pitch by this for each mm farther away
#define BALL_ADC_LOW 1200           // lowest raw reading used for sound
#define BALL_ADC_HIGH 3350          // highest raw reading used for sound
#define END_TUNE_PLAYS 3            // number of plays for a win or loss

enum SoundMode
{
    SOUND_OFF,
    SOUND_SEQUENCE,   // follow a list of notes and rests
    SOUND_BALL_TONE   // pitch follows ball height
};

enum AfterSequence
{
    THEN_REPEAT,      // repeat the welcome tune
    THEN_BALL_TONE,   // target beeps end
    THEN_WELCOME,     // win or lose tune ends
    THEN_SILENT       // countdown ends
};

static enum SoundMode mode = SOUND_OFF;
static const struct Step * steps;   // tune currently playing
static uint32_t stepCount;          // notes and rests in this tune
static uint32_t stepIndex;          // current note or rest
static uint32_t stepStartTime;      // start of this step in Timer 2 us
static enum AfterSequence afterSequence;  // what to play at the end
static uint32_t playsLeft;          // includes the current play

static int32_t filteredBall;        // ball ADC for pitch, 0 before first valid reading
static uint32_t lastBallTime;       // last pitch update check, us
static uint32_t lastDistance;       // distance used for the last pitch, mm

static void startSoundSequence(const struct Step * list, uint32_t count, enum AfterSequence after);
static void updateSoundSequence(uint32_t now);
static void startBallTone(void);
static void updateBallTone(uint32_t now);
static uint32_t distanceToTone(uint32_t distance);

struct Step
{
    uint32_t frequency;  // pitch in Hz, 0 for silence
    uint32_t ms;         // time to hold the note or rest
};

// Welcome sound , 30 ms between notes
static const struct Step welcomeTune[] = {
    {659, 170}, {0, 30}, {622, 170}, {0, 30}, {659, 170}, {0, 30},
    {622, 170}, {0, 30}, {659, 170}, {0, 30}, {494, 170}, {0, 30},
    {587, 170}, {0, 30}, {523, 170}, {0, 30}, {440, 570}, {0, 30},
    {0, 1000}               // pause before repeating
};

// Prepare to play sound countdown, one beep per second followed by a longer go beep
static const struct Step countdown[] = {
    {1000, 200}, {0, 800},  // 3
    {1000, 200}, {0, 800},  // 2
    {1000, 200}, {0, 800},  // 1
    {1500, 500}             // go
};

// target cue, one note and one rest per beep
static const struct Step beeps[] = {
    {1500, 130}, {0, 100}, {1500, 130}, {0, 100}, {1500, 130}, {0, 100}
};

// win tune, rising notes with the last note held
static const struct Step winTune[] = {
    {523, 150}, {0, 30},    // C5
    {659, 150}, {0, 30},    // E5
    {784, 150}, {0, 30},    // G5
    {1047, 600},            // C6
    {0, 400}                // pause before repeating
};

// lose tune, falling high-low pairs followed by two low beeps
static const struct Step loseTune[] = {
    {1000, 70}, {750, 70}, {900, 70}, {675, 70}, {810, 70}, {610, 70},
    {730, 70}, {550, 70}, {660, 70}, {495, 70}, {590, 70}, {445, 70},
    {530, 70}, {400, 70}, {480, 70}, {360, 70}, {0, 150},
    {200, 120}, {0, 80}, {200, 120}, {0, 400}
};

///////// playback control ////////////

// each main loop pass, update the active sound: timed notes or pitch from ball height
void updateSounds(void)
{
    uint32_t now = readTimer2();      // current Timer 2 time, us

    if(mode == SOUND_SEQUENCE)        // # IF a tune or beep sequence is playing
    {
        updateSoundSequence(now);     // advance when the current note or rest ends
    }
    else if(mode == SOUND_BALL_TONE)  // # IF the speaker is reporting ball height
    {
        updateBallTone(now);          // adjust pitch when the measured height changes
    }
}

// start a sound sequence by playing and timing its first note or rest
static void startSoundSequence(const struct Step * list, uint32_t count, enum AfterSequence after)
{
    steps = list;
    stepCount = count;
    stepIndex = 0;
    afterSequence = after;         // save what to do after the last note
    playsLeft = 1;                 // win and lose tunes set their repeat count after this call

    stepStartTime = readTimer2();  // save when the first step starts, us
    playTone(steps[0].frequency);  // play the first pitch now, 0 Hz for a rest
    mode = SOUND_SEQUENCE;         // updateSounds will check the note timing each pass
}

// advance the sound sequence when the current note or rest ends
static void updateSoundSequence(uint32_t now)
{
    if(now - stepStartTime < steps[stepIndex].ms * 1000)         // # IF elapsed us is less than the note or rest duration
    {
        return;                                                  // keep playing this step
    }

    stepStartTime = stepStartTime + steps[stepIndex].ms * 1000;  // time the next step from the scheduled end of this one
    stepIndex = stepIndex + 1;

    if(stepIndex >= stepCount)                                   // # IF the last step has finished
    {
        if(afterSequence == THEN_SILENT)                         // # IF the countdown just ended
        {
            stopSounds();                                        // mute the speaker
            return;
        }

        if(afterSequence == THEN_BALL_TONE)                      // # IF the target beeps just ended
        {
            startBallTone();                                     // switch to pitch feedback for the ball
            return;
        }

        if(afterSequence == THEN_WELCOME)                        // # IF a win or lose tune just finished
        {
            playsLeft = playsLeft - 1;                           // one fewer play remaining

            if(playsLeft == 0)                                   // # IF all result tune plays are finished
            {
                startWelcomeTune();                              // return to the welcome tune
                return;
            }

            stepIndex = 0;
            playTone(steps[stepIndex].frequency);                // replay the result tune from its first note
            return;
        }

        stepIndex = 0;                                           // repeat the welcome tune
    }

    playTone(steps[stepIndex].frequency);                        // play the new note or rest
}

// stop playback and mute the speaker
void stopSounds(void)
{
    mode = SOUND_OFF;
    stopSpeaker();
}


///////// before play ////////////

// repeat the welcome tune until another sound takes over
void startWelcomeTune(void)
{
    startSoundSequence(welcomeTune, sizeof(welcomeTune) / sizeof(welcomeTune[0]), THEN_REPEAT);
}

// play the countdown and go beep, then fall silent
void startCountdownBeeps(void)
{
    startSoundSequence(countdown, sizeof(countdown) / sizeof(countdown[0]), THEN_SILENT);
}

//////////// during play ////////////

// announce the target LED with beeps, then switch to the ball pitch
void startTargetBeeps(uint32_t led)
{
    uint32_t count = 4 - led;                      // top = 3 beeps, middle = 2, bottom = 1

    if(led < 1 || led > 3)                         // # IF the LED number is outside 1 to 3
    {
        return;                                    // keep the current sound
    }

    startSoundSequence(beeps, count * 2, THEN_BALL_TONE);  // two steps per beep (note and rest)
}

// switch to ball-height feedback and wait for the first reading
static void startBallTone(void)
{
    filteredBall = 0;             // start a fresh pitch filter
    lastDistance = 0;
    lastBallTime = readTimer2();  // time the first sample from here
    stopSpeaker();                // silence between the last beep and first ball tone
    mode = SOUND_BALL_TONE;
}

// update the ball pitch from the sensor once per millisecond
static void updateBallTone(uint32_t now)
{
    int32_t raw;
    uint32_t distance;

    if(now - lastBallTime < 1000)                            // # IF less than 1 ms since the last check
    {
        return;                                              // keep the current pitch
    }
    lastBallTime = now;

    raw = (int32_t)readBallSensor();

    if(raw < BALL_ADC_LOW || raw > BALL_ADC_HIGH)            // # IF the raw ball ADC is outside the sound range
    {
        filteredBall = 0;                                    // restart the pitch filter on the next valid sample
        lastDistance = 0;                                    // forget the last pitch distance
        stopSpeaker();                                       // silence the out-of-range tone
        return;
    }

    if(filteredBall == 0)                                    // # IF this is the first valid reading
    {
        filteredBall = raw;                                  // start the filter at the measured ADC value
    }

    filteredBall = filteredBall + (raw - filteredBall) / 8;  // move one eighth of the way toward the new reading

    distance = calculateBallDistanceMm((uint32_t)filteredBall);

    if(distance != lastDistance)                             // # IF the filtered distance changed
    {
        lastDistance = distance;
        playTone(distanceToTone(distance));                  // play the pitch for this distance
    }
}

// convert ball distance in mm to pitch in Hz, higher ball gives higher pitch
static uint32_t distanceToTone(uint32_t distance)
{
    float tone = TONE_HIGH_HZ;
    uint32_t mm;

    if(distance < BALL_NEAR_MM)           // # IF closer than the top of the pitch range
    {
        distance = BALL_NEAR_MM;          // use the highest pitch
    }

    if(distance > BALL_FAR_MM)            // # IF farther than the bottom of the pitch range
    {
        distance = BALL_FAR_MM;           // use the lowest pitch
    }

    for(mm = BALL_NEAR_MM; mm < distance; mm++)
    {
        tone = tone * TONE_RATIO_PER_MM;  // lower the pitch by the same ratio per mm
    }
    return (uint32_t)tone;
}

///////// after play /////////////

// play the win tune three times, then return to the welcome tune
void startWinTune(void)
{
    startSoundSequence(winTune, sizeof(winTune) / sizeof(winTune[0]), THEN_WELCOME);
    playsLeft = END_TUNE_PLAYS;
}

// play the lose tune three times, then return to the welcome tune
void startLoseTune(void)
{
    startSoundSequence(loseTune, sizeof(loseTune) / sizeof(loseTune[0]), THEN_WELCOME);
    playsLeft = END_TUNE_PLAYS;
}



