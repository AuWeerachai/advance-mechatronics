#include "ball_height_control.h"
#include "config_output.h"
#include "config_sensor.h"

struct HeightPID {
    float kp, ki, kd;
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

uint32_t handToBallDistanceMm(uint32_t handCm)
{
    static const struct { uint32_t handCm, ballMm; } points[] = {
        {HAND_BOTTOM_CM, BALL_BOTTOM_COMMAND_MM},
        {HAND_AT_BOTTOM_LED_CM, BALL_BOTTOM_DISTANCE_MM},
        {HAND_AT_MIDDLE_LED_CM, BALL_MIDDLE_DISTANCE_MM},
        {HAND_AT_TOP_LED_CM, BALL_TOP_DISTANCE_MM},
        {HAND_TOP_CM, BALL_TOP_COMMAND_MM}
    };
    if(handCm < HAND_BOTTOM_CM || handCm > HAND_TOP_CM) return 0;

    for(uint32_t i = 1; i < sizeof(points) / sizeof(points[0]); i++)
    {
        if(handCm <= points[i].handCm)
        {
            uint32_t handSpan = points[i].handCm - points[i - 1].handCm;
            uint32_t ballSpan = points[i - 1].ballMm - points[i].ballMm;
            uint32_t handRise = handCm - points[i - 1].handCm;
            return points[i - 1].ballMm - (handRise * ballSpan + handSpan / 2) / handSpan;
        }
    }
    return 0;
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
        near.kd + fraction * (far.kd - near.kd)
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

    // Reset the hover correction when the hand commands a new height.
    uint32_t changeMm = targetMm > integralTargetMm ? targetMm - integralTargetMm : integralTargetMm - targetMm;
    if(!integralTargetMm || changeMm > HEIGHT_TRIM_RESET_MM)
    {
        integralTargetMm = targetMm;
        integralRPM = 0;
    }

    struct HeightPID gains = gainsForTarget(targetMm);
    float distanceCm = measuredMm * 0.1f;
    // The sensor faces down. A ball below the command needs more fan speed.
    float error = distanceCm - referenceCm;
    float baseRPM = HEIGHT_HOVER_RPM + gains.kp * error + gains.kd * ballSpeed(now, distanceCm);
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
