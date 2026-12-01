#ifndef GAME_CONFIG_H
#define GAME_CONFIG_H

#include <stdint.h>

// Game rules. Each round always uses the full reposition and holding periods.
#ifndef TARGET_ROUND_COUNT
#define TARGET_ROUND_COUNT 3U
#endif
#ifndef TARGET_REPOSITION_US
#define TARGET_REPOSITION_US 12000000U
#endif
#ifndef TARGET_HOLD_US
#define TARGET_HOLD_US 3000000U
#endif
#ifndef TARGET_REQUIRED_PERCENT
#define TARGET_REQUIRED_PERCENT 50U // Ball must be in range for half of the hold time.
#endif

#ifndef CAPTURES_TO_WIN
#define CAPTURES_TO_WIN 2U
#endif
#if CAPTURES_TO_WIN < 1 || CAPTURES_TO_WIN > TARGET_ROUND_COUNT
#error "The winning score must be reachable in the configured number of rounds."
#endif

#define GAME_DURATION_US (TARGET_ROUND_COUNT * (TARGET_REPOSITION_US + TARGET_HOLD_US))

// Measured DOWN from the top SHARP sensor to the ball at each LED.
// LED1 = top (nearest sensor), LED2 = middle, LED3 = bottom (farthest sensor).
// Rounded cm for status display only. Scoring uses calibrated ball distance in mm.
#ifndef TARGET_LED_1_DISTANCE_CM
#define TARGET_LED_1_DISTANCE_CM 24U
#endif
#ifndef TARGET_LED_2_DISTANCE_CM
#define TARGET_LED_2_DISTANCE_CM 40U
#endif
#ifndef TARGET_LED_3_DISTANCE_CM
#define TARGET_LED_3_DISTANCE_CM 57U
#endif


#define AIR_AT_START 100U
#define AIR_MAXIMUM 100U
#define AIR_PER_LED 10U
#ifndef PUMPS_PER_AIR_LED
#define PUMPS_PER_AIR_LED 1U
#endif
// PWM is in parts per 1000. A full tank lasts one round at the reference duty.
#define AIR_REFERENCE_PWM 538U // Initial estimate at 3950 RPM from the measured fan curve.
#define AIR_FULL_BUDGET ((uint64_t)AIR_REFERENCE_PWM * ((uint64_t)TARGET_REPOSITION_US + TARGET_HOLD_US))
#define AIR_BUDGET_PER_PERCENT (AIR_FULL_BUDGET / AIR_MAXIMUM)
// Include raw sensor readings in normal game status.
#define PRINT_SENSOR_DEBUG 1


#if TARGET_ROUND_COUNT == 0 || TARGET_ROUND_COUNT > 3 || TARGET_REPOSITION_US == 0 || TARGET_HOLD_US == 0
#error "Select 1 to 3 rounds and positive target periods."
#endif
#if TARGET_REQUIRED_PERCENT > 100 || PUMPS_PER_AIR_LED == 0
#error "Check the holding percentage and pumps per air LED."
#endif
#if TARGET_REPOSITION_US > UINT32_MAX
#error "Reposition time must fit the 32-bit microsecond timer."
#endif
#if TARGET_HOLD_US > 60000000U
#error "Keep the holding period within 60 seconds."
#endif

// Round upward so a fraction of a microsecond cannot lower the pass requirement.
#define TARGET_REQUIRED_TIME_US ((uint32_t)(((uint64_t)TARGET_HOLD_US * TARGET_REQUIRED_PERCENT + 99U) / 100U))

#endif
