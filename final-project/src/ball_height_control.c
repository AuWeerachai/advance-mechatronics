#include "ball_height_control.h"
#include "config_output.h"
#include "config_sensor.h"
// PID gains and hover RPM for each LED
struct HeightPID
{
    float kp, ki, kd, hoverRPM;
};

static const struct HeightPID top = HEIGHT_PID_TOP;
static const struct HeightPID middle = HEIGHT_PID_MIDDLE;
static const struct HeightPID bottom = HEIGHT_PID_BOTTOM;

static float referenceCm, integralRPM;          // filtered target in cm, I correction in RPM
static uint32_t integralTargetMm, previousTime; // last target in mm (0 = idle), last update in us
static uint32_t sampleCount, nextSample;        // saved readings and next slot

static struct
{
    uint32_t time;  // sample time in us
    float cm;       // ball distance from sensor face
} motion[HEIGHT_SPEED_SAMPLES];

// keep a value between its lower and upper limits
static float limit(float value, float minimum, float maximum)
{
    if(value < minimum)
    {
        return minimum;
    }
    if(value > maximum)
    {
        return maximum;
    }
    return value;
}

// hand sweep 2026-12-01, 22.5 to 58.5 cm split into three 12 cm zones

// map hand height to the bottom, middle or top LED distance
uint32_t handToBallDistanceMm(uint32_t handCm)
{
    static uint32_t zone = 0;  // 0 = no hand, 1 = bottom, 2 = middle, 3 = top

    if(handCm < HAND_BOTTOM_CM || handCm > HAND_TOP_CM)
    {
        zone = 0;
        return 0;              // out of range, no target
    }

    if(zone == 0)              // first valid hand reading, use plain zone borders
    {
        if(handCm <= 34)
        {
            zone = 1;
        }
        else if(handCm <= 46)
        {
            zone = 2;
        }
        else
        {
            zone = 3;
        }
    }
    else                       // hand already in a zone, use separate thresholds for up and down
    {
        if(zone == 1 && handCm >= HAND_UP_TO_MIDDLE_CM)
        {
            zone = 2;
        }
        if(zone == 2 && handCm >= HAND_UP_TO_HIGH_CM)
        {
            zone = 3;
        }
        if(zone == 3 && handCm <= HAND_DOWN_TO_MIDDLE_CM)
        {
            zone = 2;
        }
        if(zone == 2 && handCm <= HAND_DOWN_TO_LOW_CM)
        {
            zone = 1;
        }

        if(handCm >= HAND_UP_TO_HIGH_CM)
        {
            zone = 3;          // jump straight to top
        }
        if(handCm <= HAND_DOWN_TO_LOW_CM)
        {
            zone = 1;          // jump straight to bottom
        }
    }

    if(zone == 1)
    {
        return BALL_BOTTOM_DISTANCE_MM;
    }
    if(zone == 2)
    {
        return BALL_MIDDLE_DISTANCE_MM;
    }
    return BALL_TOP_DISTANCE_MM;
}

// restart the ball speed estimate after a missed reading
void skipBallHeightSample(uint32_t now)
{
    sampleCount = 0;     // start fresh with the next valid ball reading
    nextSample = 0;
    previousTime = now;  // new time for measuring the next gap
}

// reset the height controller for a fresh start
void resetBallHeightControl(void)
{
    referenceCm = 0;       // clear filtered target
    integralRPM = 0;       // clear hover correction
    integralTargetMm = 0;  // 0 = controller idle
    skipBallHeightSample(0);
}

// blend PID gains and hover RPM between the nearest LEDs
static struct HeightPID gainsForTarget(uint32_t targetMm)
{
    if(targetMm <= BALL_TOP_DISTANCE_MM)
    {
        return top;
    }
    if(targetMm >= BALL_BOTTOM_DISTANCE_MM)
    {
        return bottom;
    }

    struct HeightPID near = top, far = middle;                       // target between top and middle
    uint32_t nearMm = BALL_TOP_DISTANCE_MM, farMm = BALL_MIDDLE_DISTANCE_MM;
    if(targetMm > BALL_MIDDLE_DISTANCE_MM)                           // switch to middle and bottom for a lower target
    {
        near = middle;
        far = bottom;
        nearMm = BALL_MIDDLE_DISTANCE_MM;
        farMm = BALL_BOTTOM_DISTANCE_MM;
    }

    float fraction = (float)(targetMm - nearMm) / (farMm - nearMm);  // 0 at the nearer LED, 1 at the farther LED
    struct HeightPID gains =
    {
        near.kp + fraction * (far.kp - near.kp),
        near.ki + fraction * (far.ki - near.ki),
        near.kd + fraction * (far.kd - near.kd),
        near.hoverRPM + fraction * (far.hoverRPM - near.hoverRPM)
    };
    return gains;
}

// estimate ball speed in cm/s from recent distance readings
static float ballSpeed(uint32_t now, float distanceCm)
{
    motion[nextSample].time = now;
    motion[nextSample].cm = distanceCm;                                           // pair distance with its sample time
    nextSample = (nextSample + 1) % HEIGHT_SPEED_SAMPLES;                         // reuse oldest slot when full

    if(sampleCount < HEIGHT_SPEED_SAMPLES)
    {
        sampleCount++;
    }
    if(sampleCount < HEIGHT_SPEED_MIN_SAMPLES)
    {
        return 0;                                                                 // wait for enough readings to estimate speed
    }

    float tSum = 0, dSum = 0, tt = 0, td = 0;
    for(uint32_t i = 0; i < sampleCount; i++)
    {
        float t = -(float)(now - motion[i].time) * 0.000001f;                     // sample time relative to now, in seconds
        float d = motion[i].cm - distanceCm;                                      // sample distance relative to now, in cm
        tSum += t;
        dSum += d;
        tt += t * t;
        td += t * d;
    }

    float denominator = sampleCount * tt - tSum * tSum;
    return denominator > 0 ? (sampleCount * td - tSum * dSum) / denominator : 0;  // slope in cm/s, positive = falling
}

// use ball position and speed to request fan RPM
uint32_t requestHeightRPM(uint32_t targetMm, uint32_t measuredMm, uint32_t rpm,
                          uint32_t now, uint32_t airLimited)
{
    uint32_t elapsed = now - previousTime;
    if(integralTargetMm && elapsed > HEIGHT_MAX_INTERVAL_US)
    {
        resetBallHeightControl();                                                               // restart after a long gap between samples
    }
    float dt = integralTargetMm ? elapsed * 0.000001f : 0;                                      // seconds since last update, 0 on the first sample
    previousTime = now;

    float targetCm = targetMm * 0.1f;
    if(!integralTargetMm)
    {
        referenceCm = targetCm;                                                                 // start at the requested distance
    }
    referenceCm += dt / (HEIGHT_COMMAND_FILTER_S + dt) * (targetCm - referenceCm);              // smooth later target changes

    if(!integralTargetMm)
    {
        integralRPM = 0;                                                                        // keep I across zone changes, clear it on startup
    }
    integralTargetMm = targetMm;

    struct HeightPID gains = gainsForTarget(targetMm);
    float distanceCm = measuredMm * 0.1f;
    float error = distanceCm - referenceCm;                                                     // positive when ball is below target
    float baseRPM = gains.hoverRPM + gains.kp * error + gains.kd * ballSpeed(now, distanceCm);  // hover RPM + position correction + speed correction

    float nextIntegral = integralRPM;
    if(rpm)                                                                                     // only integrate with fan RPM feedback
    {
        float errorForI = limit(error, -HEIGHT_INTEGRAL_ERROR_CM, HEIGHT_INTEGRAL_ERROR_CM);    // limit the error used by I
        nextIntegral = limit(integralRPM + gains.ki * errorForI * dt,
                             -HEIGHT_TRIM_LIMIT_RPM, HEIGHT_TRIM_LIMIT_RPM);                    // cap I correction in RPM
    }

    float request = baseRPM + nextIntegral;
    if(!((error > 0 && (request > FAN_MAX_RPM || airLimited)) || (error < 0 && request < 0)))
    {
        integralRPM = nextIntegral;                                                             // keep new I unless it pushes farther into a limit
    }

    return (uint32_t)(limit(baseRPM + integralRPM, 0, FAN_MAX_RPM) + 0.5f);                     // limit to fan range, round to nearest RPM
}
