// headers for the controller and its tuning
#include "ball_height_control.h"
#include "config_output.h"
#include "config_sensor.h"

// pid gains plus the rpm that hovers the ball
struct HeightPID {
    // gains and hover rpm
    float kp, ki, kd, hoverRPM;
};

// tuned gains for each led height
static const struct HeightPID top = HEIGHT_PID_TOP;
static const struct HeightPID middle = HEIGHT_PID_MIDDLE;
static const struct HeightPID bottom = HEIGHT_PID_BOTTOM;

// filtered target cm and I term in rpm
static float referenceCm, integralRPM;
// last target (0 = not running) and last update time
static uint32_t integralTargetMm, previousTime;
// how many speed samples we have and next slot
static uint32_t sampleCount, nextSample;
// recent (time, cm) samples for the speed estimate
static struct { uint32_t time; float cm; } motion[HEIGHT_SPEED_SAMPLES];

// clamp a float between min and max
static float limit(float value, float minimum, float maximum)
{
    // too low
    if(value < minimum) return minimum;
    // too high
    if(value > maximum) return maximum;
    // in range
    return value;
}

// Hand zones (calibrated 2026-12-01 from a hand sweep: low 22.5 cm, high 58.5 cm,
// split into three 12 cm zones). Each zone holds the ball at one LED:
//   low zone    -> bottom LED
//   middle zone -> middle LED
//   high zone   -> top LED
// To change zones, the hand must cross the border by 1.5 cm, so a hand resting
// on a border does not make the ball jump back and forth.
uint32_t handToBallDistanceMm(uint32_t handCm)
{
    static uint32_t zone = 0; // 0 = no hand, 1 = low, 2 = middle, 3 = high.

    // hand out of range
    if(handCm < HAND_BOTTOM_CM || handCm > HAND_TOP_CM)
    {
        zone = 0; // No valid hand: the caller stops the fan.
        // 0 means no target
        return 0;
    }

    // no zone yet
    if(zone == 0)
    {
        // Hand just appeared: pick the zone from the plain borders (34.5 and 46.5 cm).
        if(handCm <= 34) zone = 1;
        // middle band
        else if(handCm <= 46) zone = 2;
        // anything higher is the high zone
        else zone = 3;
    }
    // already in a zone, use hysteresis
    else
    {
        // Change zone only after crossing a border by 1.5 cm.
        if(zone == 1 && handCm >= HAND_UP_TO_MIDDLE_CM) zone = 2;
        // middle up to high
        if(zone == 2 && handCm >= HAND_UP_TO_HIGH_CM) zone = 3;
        // high down to middle
        if(zone == 3 && handCm <= HAND_DOWN_TO_MIDDLE_CM) zone = 2;
        // middle down to low
        if(zone == 2 && handCm <= HAND_DOWN_TO_LOW_CM) zone = 1;
        if(handCm >= HAND_UP_TO_HIGH_CM) zone = 3;  // Big jumps go straight to the end zones.
        // big drop goes straight to low
        if(handCm <= HAND_DOWN_TO_LOW_CM) zone = 1;
    }

    // low zone holds the ball at the bottom led
    if(zone == 1) return BALL_BOTTOM_DISTANCE_MM;
    // middle zone, middle led
    if(zone == 2) return BALL_MIDDLE_DISTANCE_MM;
    // high zone, top led
    return BALL_TOP_DISTANCE_MM;
}

// restart the speed estimate
void skipBallHeightSample(uint32_t now)
{
    // Start a fresh speed estimate on the next valid ball reading.
    sampleCount = 0;
    // next slot back to 0
    nextSample = 0;
    // treat now as the last update
    previousTime = now;
}

// full reset of the height controller
void resetBallHeightControl(void)
{
    // clear filtered target and I
    referenceCm = 0;
    integralRPM = 0;
    // 0 marks the controller as not running
    integralTargetMm = 0;
    // clear speed samples too
    skipBallHeightSample(0);
}

// blend gains between the two nearest leds
static struct HeightPID gainsForTarget(uint32_t targetMm)
{
    // at or above the top led, top gains
    if(targetMm <= BALL_TOP_DISTANCE_MM) return top;
    // at or below bottom, bottom gains
    if(targetMm >= BALL_BOTTOM_DISTANCE_MM) return bottom;

    // assume we're between top and middle
    struct HeightPID near = top, far = middle;
    // and their distances
    uint32_t nearMm = BALL_TOP_DISTANCE_MM, farMm = BALL_MIDDLE_DISTANCE_MM;
    // actually between middle and bottom
    if(targetMm > BALL_MIDDLE_DISTANCE_MM)
    {
        // swap to middle/bottom
        near = middle;
        far = bottom;
        nearMm = BALL_MIDDLE_DISTANCE_MM;
        farMm = BALL_BOTTOM_DISTANCE_MM;
    }
    // how far we are between the two leds, 0 to 1
    float fraction = (float)(targetMm - nearMm) / (farMm - nearMm);
    // linear blend of every gain
    struct HeightPID gains = {
        near.kp + fraction * (far.kp - near.kp),
        near.ki + fraction * (far.ki - near.ki),
        near.kd + fraction * (far.kd - near.kd),
        near.hoverRPM + fraction * (far.hoverRPM - near.hoverRPM)
    };
    // blended gains
    return gains;
}

// estimate ball speed from recent samples
static float ballSpeed(uint32_t now, float distanceCm)
{
    // Fit the slope of the recent distance readings in cm/s.
    motion[nextSample].time = now;
    // and its distance
    motion[nextSample].cm = distanceCm;
    // advance the ring slot
    nextSample = (nextSample + 1) % HEIGHT_SPEED_SAMPLES;
    // grow the count until full
    if(sampleCount < HEIGHT_SPEED_SAMPLES) sampleCount++;
    // not enough data yet, call it 0
    if(sampleCount < HEIGHT_SPEED_MIN_SAMPLES) return 0;

    // least-squares sums
    float tSum = 0, dSum = 0, tt = 0, td = 0;
    // go over every stored sample
    for(uint32_t i = 0; i < sampleCount; i++)
    {
        // sample age in seconds, negative = past
        float t = -(float)(now - motion[i].time) * 0.000001f;
        // distance relative to now
        float d = motion[i].cm - distanceCm;
        // accumulate the sums
        tSum += t;
        dSum += d;
        tt += t * t;
        td += t * d;
    }
    // slope denominator
    float denominator = sampleCount * tt - tSum * tSum;
    // slope in cm/s, 0 if degenerate
    return denominator > 0 ? (sampleCount * td - tSum * dSum) / denominator : 0;
}

// height pid: returns the fan rpm request
uint32_t requestHeightRPM(uint32_t targetMm, uint32_t measuredMm, uint32_t rpm,
                          uint32_t now, uint32_t airLimited)
{
    // us since last call
    uint32_t elapsed = now - previousTime;
    // long gap, start the controller over
    if(integralTargetMm && elapsed > HEIGHT_MAX_INTERVAL_US) resetBallHeightControl();
    // dt in seconds, 0 on the first call
    float dt = integralTargetMm ? elapsed * 0.000001f : 0;
    // remember for next time
    previousTime = now;
    // target in cm
    float targetCm = targetMm * 0.1f;
    // first call, jump the reference to the target
    if(!integralTargetMm) referenceCm = targetCm;
    // low-pass the reference toward the target
    referenceCm += dt / (HEIGHT_COMMAND_FILTER_S + dt) * (targetCm - referenceCm);

    // Keep the hover correction (I) when the zone changes: each LED has its own hover
    // RPM, so I only holds the small leftover error and should not restart from zero.
    if(!integralTargetMm) integralRPM = 0;
    // mark running with the current target
    integralTargetMm = targetMm;

    // gains for this height
    struct HeightPID gains = gainsForTarget(targetMm);
    // measured distance in cm
    float distanceCm = measuredMm * 0.1f;
    // The sensor faces down. A ball below the command needs more fan speed.
    float error = distanceCm - referenceCm;
    // hover + P + D on ball speed
    float baseRPM = gains.hoverRPM + gains.kp * error + gains.kd * ballSpeed(now, distanceCm);
    // start from the current I
    float nextIntegral = integralRPM;
    // only grow I if the fan is spinning
    if(rpm)
    {
        // clamp the error used for I
        float errorForI = limit(error, -HEIGHT_INTEGRAL_ERROR_CM, HEIGHT_INTEGRAL_ERROR_CM);
        // add to I and cap the trim
        nextIntegral = limit(integralRPM + gains.ki * errorForI * dt,
                             -HEIGHT_TRIM_LIMIT_RPM, HEIGHT_TRIM_LIMIT_RPM);
    }
    // total request with the new I
    float request = baseRPM + nextIntegral;
    // anti-windup: don't keep I if maxed out or out of air
    if(!((error > 0 && (request > FAN_MAX_RPM || airLimited)) || (error < 0 && request < 0)))
        integralRPM = nextIntegral;

    // clamp to fan range and round
    return (uint32_t)(limit(baseRPM + integralRPM, 0, FAN_MAX_RPM) + 0.5f);
}
