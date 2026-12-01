#ifndef GAME_CONFIG_H
#define GAME_CONFIG_H

#include <stdint.h>

// Enabled only by make game-dev. Default builds use the competition rules.
#ifndef GAME_CONTROLLER_DEV
#define GAME_CONTROLLER_DEV 0
#endif

// Game rules. Each round always uses the full reposition and holding periods.
#ifndef TARGET_ROUND_COUNT
#define TARGET_ROUND_COUNT 5U
#endif
#ifndef TARGET_REPOSITION_US
#define TARGET_REPOSITION_US 100000000U
#endif
#ifndef TARGET_HOLD_US
#define TARGET_HOLD_US 4000000U
#endif
#ifndef TARGET_REQUIRED_PERCENT
#define TARGET_REQUIRED_PERCENT 80U
#endif

// Measured DOWN from the top SHARP sensor to the ball at each LED.
// LED1 = top (nearest sensor), LED2 = middle, LED3 = bottom (farthest sensor).
// Rounded cm for status display only. Target acceptance uses the confirmed ADC bands.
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
#define AIR_DRAIN_PER_SECOND 3U


#if TARGET_ROUND_COUNT == 0 || TARGET_REPOSITION_US == 0 || TARGET_HOLD_US == 0
#error "Round count and target periods must be greater than zero."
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
