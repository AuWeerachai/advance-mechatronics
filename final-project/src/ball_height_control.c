#include "ball_height_control.h"
#include "config_output.h"
#include "config_sensor.h"

struct HeightPID {
    float kp, ki, kd, hoverRPM;
};

static const struct HeightPID top = HEIGHT_PID_TOP;
static const struct HeightPID middle = HEIGHT_PID_MIDDLE;
static const struct HeightPID bottom = HEIGHT_PID_BOTTOM;

static float referenceCm, integralRPM;
static uint32_t integralTargetMm, previousTime;
static uint32_t sampleCount, nextSample;
static struct { uint32_t time; float cm; } motion[HEIGHT_SPEED_SAMPLES];

static float limit(float value, float minimum, float maximum)
{
    if(value < minimum) return minimum;
    if(value > maximum) return maximum;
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

    if(handCm < HAND_BOTTOM_CM || handCm > HAND_TOP_CM)
    {
        zone = 0; // No valid hand: the caller stops the fan.
        return 0;
    }

    if(zone == 0)
    {
        // Hand just appeared: pick the zone from the plain borders (34.5 and 46.5 cm).
        if(handCm <= 34) zone = 1;
        else if(handCm <= 46) zone = 2;
        else zone = 3;
    }
    else
    {
        // Change zone only after crossing a border by 1.5 cm.
        if(zone == 1 && handCm >= HAND_UP_TO_MIDDLE_CM) zone = 2;
        if(zone == 2 && handCm >= HAND_UP_TO_HIGH_CM) zone = 3;
        if(zone == 3 && handCm <= HAND_DOWN_TO_MIDDLE_CM) zone = 2;
        if(zone == 2 && handCm <= HAND_DOWN_TO_LOW_CM) zone = 1;
        if(handCm >= HAND_UP_TO_HIGH_CM) zone = 3;  // Big jumps go straight to the end zones.
        if(handCm <= HAND_DOWN_TO_LOW_CM) zone = 1;
    }

    if(zone == 1) return BALL_BOTTOM_DISTANCE_MM;
    if(zone == 2) return BALL_MIDDLE_DISTANCE_MM;
    return BALL_TOP_DISTANCE_MM;
}

void skipBallHeightSample(uint32_t now)
{
    // Start a fresh speed estimate on the next valid ball reading.
    sampleCount = 0;
    nextSample = 0;
    previousTime = now;
}

void resetBallHeightControl(void)
{
    referenceCm = 0;
    integralRPM = 0;
    integralTargetMm = 0;
    skipBallHeightSample(0);
}

static struct HeightPID gainsForTarget(uint32_t targetMm)
{
    if(targetMm <= BALL_TOP_DISTANCE_MM) return top;
    if(targetMm >= BALL_BOTTOM_DISTANCE_MM) return bottom;

    struct HeightPID near = top, far = middle;
    uint32_t nearMm = BALL_TOP_DISTANCE_MM, farMm = BALL_MIDDLE_DISTANCE_MM;
    if(targetMm > BALL_MIDDLE_DISTANCE_MM)
    {
        near = middle;
        far = bottom;
        nearMm = BALL_MIDDLE_DISTANCE_MM;
        farMm = BALL_BOTTOM_DISTANCE_MM;
    }
    float fraction = (float)(targetMm - nearMm) / (farMm - nearMm);
    struct HeightPID gains = {
        near.kp + fraction * (far.kp - near.kp),
        near.ki + fraction * (far.ki - near.ki),
        near.kd + fraction * (far.kd - near.kd),
        near.hoverRPM + fraction * (far.hoverRPM - near.hoverRPM)
    };
    return gains;
}

static float ballSpeed(uint32_t now, float distanceCm)
{
    // Fit the slope of the recent distance readings in cm/s.
    motion[nextSample].time = now;
    motion[nextSample].cm = distanceCm;
    nextSample = (nextSample + 1) % HEIGHT_SPEED_SAMPLES;
    if(sampleCount < HEIGHT_SPEED_SAMPLES) sampleCount++;
    if(sampleCount < HEIGHT_SPEED_MIN_SAMPLES) return 0;

    float tSum = 0, dSum = 0, tt = 0, td = 0;
    for(uint32_t i = 0; i < sampleCount; i++)
    {
        float t = -(float)(now - motion[i].time) * 0.000001f;
        float d = motion[i].cm - distanceCm;
        tSum += t;
        dSum += d;
        tt += t * t;
        td += t * d;
    }
    float denominator = sampleCount * tt - tSum * tSum;
    return denominator > 0 ? (sampleCount * td - tSum * dSum) / denominator : 0;
}

uint32_t requestHeightRPM(uint32_t targetMm, uint32_t measuredMm, uint32_t rpm,
                          uint32_t now, uint32_t airLimited)
{
    uint32_t elapsed = now - previousTime;
    if(integralTargetMm && elapsed > HEIGHT_MAX_INTERVAL_US) resetBallHeightControl();
    float dt = integralTargetMm ? elapsed * 0.000001f : 0;
    previousTime = now;
    float targetCm = targetMm * 0.1f;
    if(!integralTargetMm) referenceCm = targetCm;
    referenceCm += dt / (HEIGHT_COMMAND_FILTER_S + dt) * (targetCm - referenceCm);

    // Keep the hover correction (I) when the zone changes: each LED has its own hover
    // RPM, so I only holds the small leftover error and should not restart from zero.
    if(!integralTargetMm) integralRPM = 0;
    integralTargetMm = targetMm;

    struct HeightPID gains = gainsForTarget(targetMm);
    float distanceCm = measuredMm * 0.1f;
    // The sensor faces down. A ball below the command needs more fan speed.
    float error = distanceCm - referenceCm;
    float baseRPM = gains.hoverRPM + gains.kp * error + gains.kd * ballSpeed(now, distanceCm);
    float nextIntegral = integralRPM;
    if(rpm)
    {
        float errorForI = limit(error, -HEIGHT_INTEGRAL_ERROR_CM, HEIGHT_INTEGRAL_ERROR_CM);
        nextIntegral = limit(integralRPM + gains.ki * errorForI * dt,
                             -HEIGHT_TRIM_LIMIT_RPM, HEIGHT_TRIM_LIMIT_RPM);
    }
    float request = baseRPM + nextIntegral;
    if(!((error > 0 && (request > FAN_MAX_RPM || airLimited)) || (error < 0 && request < 0)))
        integralRPM = nextIntegral;

    return (uint32_t)(limit(baseRPM + integralRPM, 0, FAN_MAX_RPM) + 0.5f);
}
