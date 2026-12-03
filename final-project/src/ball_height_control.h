#ifndef BALL_HEIGHT_CONTROL_H
#define BALL_HEIGHT_CONTROL_H

#include <stdint.h>

#define HEIGHT_SAMPLE_US 10000 // Same rate as the ball sensor checks, for less control lag.
#define HAND_BOTTOM_CM 20
#define HAND_AT_BOTTOM_LED_CM 26
#define HAND_AT_MIDDLE_LED_CM 40
#define HAND_AT_TOP_LED_CM 55
#define HAND_TOP_CM 64
// Hand zone switching points (borders 34.5 and 46.5 cm, 1.5 cm overlap each side).
#define HAND_UP_TO_MIDDLE_CM 36   // low -> middle at 34.5 + 1.5
#define HAND_DOWN_TO_LOW_CM 33    // middle -> low at 34.5 - 1.5
#define HAND_UP_TO_HIGH_CM 48     // middle -> high at 46.5 + 1.5
#define HAND_DOWN_TO_MIDDLE_CM 45 // high -> middle at 46.5 - 1.5
#define BALL_BOTTOM_COMMAND_MM 685
#define BALL_TOP_COMMAND_MM 175

uint32_t handToBallDistanceMm(uint32_t handCm);
void resetBallHeightControl(void);
void skipBallHeightSample(uint32_t now);
uint32_t requestHeightRPM(uint32_t targetMm, uint32_t measuredMm, uint32_t rpm,
                          uint32_t now, uint32_t airLimited);

#endif
