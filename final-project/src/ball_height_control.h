#ifndef BALL_HEIGHT_CONTROL_H
#define BALL_HEIGHT_CONTROL_H

#include <stdint.h>

#define HEIGHT_SAMPLE_US 20000U
#define HAND_BOTTOM_CM 20U
#define HAND_AT_BOTTOM_LED_CM 26U
#define HAND_AT_MIDDLE_LED_CM 40U
#define HAND_AT_TOP_LED_CM 55U
#define HAND_TOP_CM 64U
#define BALL_BOTTOM_COMMAND_MM 685U
#define BALL_TOP_COMMAND_MM 175U

uint32_t handToBallDistanceMm(uint32_t handCm);
void resetBallHeightControl(void);
void skipBallHeightSample(uint32_t now);
uint32_t requestHeightRPM(uint32_t targetMm, uint32_t measuredMm, uint32_t rpm,
                          uint32_t now, uint32_t airLimited);

#endif
