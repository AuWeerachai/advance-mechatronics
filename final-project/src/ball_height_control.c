#include "ball_height_control.h"
#include "config_output.h"

// Demo settings. Distance is measured down from the overhead Sharp sensor.
static const struct { float cm, hoverRPM, gain; } response[] = {
    {20, 4195, 0.80f}, {30, 4020, 0.83f}, {40, 4025, 1.00f},
    {50, 4290, 1.54f}, {57, 4390, 1.00f}
};

static const float kp = 24, ki = 10, kd = 12, farKd = 4;
static float reference, integral, meanError, farTarget;
static uint32_t previousTime, sampleCount, nextSample;
static struct { uint32_t time; float cm; } motion[15];
static float gain[5], learnTime, learnTarget, position, first, low, high;

static float limit(float x, float minimum, float maximum)
{
    if(x < minimum) return minimum;
    if(x > maximum) return maximum;
    return x;
}

static float magnitude(float x)
{
    return x < 0 ? -x : x;
}

uint32_t handToBallDistanceMm(uint32_t handCm)
{
    if(handCm < HAND_BOTTOM_CM || handCm > HAND_TOP_CM) return 0;
    uint32_t span = HAND_TOP_CM - HAND_BOTTOM_CM;
    return BALL_BOTTOM_COMMAND_MM - ((handCm - HAND_BOTTOM_CM) *
           (BALL_BOTTOM_COMMAND_MM - BALL_TOP_COMMAND_MM) + span / 2) / span;
}

void resetBallHeightControl(void)
{
    reference = integral = meanError = farTarget = 0;
    learnTime = learnTarget = position = 0;
    nextSample = sampleCount = 0;
    for(uint32_t i = 0; i < 5; i++) gain[i] = 1;
}

static float ballSpeed(uint32_t now, float distance)
{
    // Fit a line through the last 15 timed observations, as in the demo.
    motion[nextSample].time = now;
    motion[nextSample].cm = distance;
    nextSample = (nextSample + 1) % 15;
    if(sampleCount < 15) sampleCount++;
    if(sampleCount < 5) return 0;
    float tSum = 0, dSum = 0, tt = 0, td = 0;
    for(uint32_t i = 0; i < sampleCount; i++)
    {
        float t = -(float)(now - motion[i].time) * 0.000001f;
        float d = motion[i].cm - distance;
        tSum += t;
        dSum += d;
        tt += t * t;
        td += t * d;
    }
    float denominator = sampleCount * tt - tSum * tSum;
    return denominator > 0 ? (sampleCount * td - tSum * dSum) / denominator : 0;
}

static uint32_t gainInterval(float distance, float *fraction)
{
    float location = limit((distance - 20) / 10, 0, 4);
    uint32_t left = location >= 4 ? 3 : (uint32_t)location;
    *fraction = location - left;
    return left;
}

static float adaptiveGain(float target, float distance, float dt, uint32_t rpm)
{
    float fraction;
    if(dt == 0 || rpm < 3000 || magnitude(target - reference) >= 2 ||
       magnitude(target - learnTarget) > 2)
    {
        learnTarget = target;
        first = low = high = position = distance;
        learnTime = 0;
    }
    else
    {
        position += dt / (0.10f + dt) * (distance - position);
        if(position < low) low = position;
        if(position > high) high = position;
        learnTime += dt;
        if(learnTime >= 0.8f)
        {
            float error = magnitude(first - target);
            float travel = magnitude(first - position);
            float change = 0;
            if(low < target - 1 && high > target + 1) change = -0.15f;
            else if((low > target + 2 || high < target - 2) && error > 3 &&
                    travel < 2 && travel < 0.25f * error) change = 0.15f;
            uint32_t i = gainInterval((first + position) / 2, &fraction);
            gain[i] = limit(gain[i] + (1 - fraction) * change, 0.6f, 1.6f);
            gain[i+1] = limit(gain[i+1] + fraction * change, 0.6f, 1.6f);
            first = low = high = position;
            learnTime = 0;
        }
    }
    uint32_t i = gainInterval(position, &fraction);
    return gain[i] + fraction * (gain[i+1] - gain[i]);
}

uint32_t requestHeightRPM(uint32_t targetMm, uint32_t measuredMm, uint32_t rpm,
                          uint32_t now, uint32_t airLimited)
{
    float target = targetMm * 0.1f, distance = measuredMm * 0.1f;
    uint32_t elapsed = now - previousTime;
    if(sampleCount && elapsed > 200000U) resetBallHeightControl();
    float dt = sampleCount ? elapsed * 0.000001f : 0;
    previousTime = now;
    if(!sampleCount) reference = target;
    reference += dt / (0.6f + dt) * (target - reference);
    float error = distance - reference;
    float speed = ballSpeed(now, distance);
    uint32_t i = 0;
    while(i < 3 && distance > response[i+1].cm) i++;
    float f = limit((distance - response[i].cm) / (response[i+1].cm - response[i].cm), 0, 1);
    float hover = response[i].hoverRPM + f * (response[i+1].hoverRPM - response[i].hoverRPM);
    float scale = response[i].gain + f * (response[i+1].gain - response[i].gain);
    scale *= adaptiveGain(target, distance, dt, rpm);
    float damping = kd + limit((distance - 40) / 10, 0, 1) * (farKd - kd);
    float base = hover + scale * kp * error + damping * speed;
    uint32_t far = target >= 50 && target <= 60;
    // Small movements of the player's hand must not repeatedly erase the integral.
    if((far && magnitude(target - farTarget) > 4) || (!far && farTarget != 0))
    {
        integral = meanError = 0;
        farTarget = far ? target : 0;
    }
    float next = integral + scale * ki * error * dt;
    if(far)
    {
        meanError += dt / (0.45f + dt) * (error - meanError);
        base += 90 - 30 * (target - 50);
        next = integral;
        if(rpm >= 3000)
        {
            next = limit(integral + 2 * ki * meanError * dt, -350, 350);
            if(target <= 55)
            {
                float weight = limit((distance - 43) / 2, 0, 1) * limit((57 - distance) / 2, 0, 1);
                float rise = (rpm - 4290.0f) * 0.0175f;
                if(rise < -0.45f * speed) rise = -0.45f * speed;
                float remaining = distance > target ? distance - target : 0;
                base -= weight * limit(65 * (rise - remaining), 0, 600);
            }
        }
    }
    else if(rpm == 0) next = integral;
    else if(error * speed < 0 && magnitude(speed) * 0.45f >= magnitude(error) && integral * error > 0)
        next = integral * 0.45f / (0.45f + dt);
    else if(integral * error < 0)
        next = integral * 0.45f / (0.45f + dt) + scale * ki * error * dt;

    if(!((next > integral && (airLimited || base + next > FAN_MAX_RPM)) ||
         (next < integral && base + next < 0))) integral = next;
    return (uint32_t)(limit(base + integral, 0, FAN_MAX_RPM) + 0.5f);
}
