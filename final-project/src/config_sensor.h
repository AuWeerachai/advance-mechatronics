#ifndef CONFIG_SENSOR_H
#define CONFIG_SENSOR_H

#include <stdint.h>

// Lever on CN11 pin 37 / PC3: raw ADC thresholds from testing its mechanical travel.
#define PUMP_LOW_ADC ((uint32_t)15)   // Below 15 is the returned position.
#define PUMP_HIGH_ADC ((uint32_t)170) // At least 170 marks the top; return low to finish the cycle.

// Hand Sharp calibration: measured with the hand sensor on PC0 (A1 / CN11 pin 38).
#define SHARP_MIN_DISTANCE_CM 20U
#define SHARP_MAX_DISTANCE_CM 70U
#define SHARP_ADC_20_CM ((uint32_t)3175)
#define SHARP_ADC_30_CM ((uint32_t)2435)
#define SHARP_ADC_40_CM ((uint32_t)1825)
#define SHARP_ADC_45_CM ((uint32_t)1780)
#define SHARP_ADC_50_CM ((uint32_t)1520)
#define SHARP_ADC_55_CM ((uint32_t)1360)
#define SHARP_ADC_60_CM ((uint32_t)1250)
#define SHARP_ADC_65_CM ((uint32_t)1180)
#define SHARP_ADC_70_CM ((uint32_t)1140)
#define SHARP_ADC_MIN ((uint32_t)1130)  // 70cm
#define SHARP_ADC_MAX ((uint32_t)3200)  // 20cm

// Replacement ball Sharp on A0 / PA3. Distances on the ruler are from its back.
#define BALL_ADC_MIN 1200U
#define BALL_ADC_MAX 3350U
#define BALL_SENSOR_DEPTH_MM 25
#define BALL_ADC_BACK_20_CM 3295 // Measured 3290-3300.
#define BALL_ADC_BACK_30_CM 2670 // Measured 2640-2700.
#define BALL_ADC_BACK_40_CM 1978 // Measured 1956-2000.
#define BALL_ADC_BACK_50_CM 1620 // Measured 1590-1650.
#define BALL_ADC_BACK_60_CM 1350
#define BALL_ADC_BACK_70_CM 1250

// Target LED positions and previous sensor's LED bench calibration.
// Positions are measured from the sensor face to the BALL CENTER.
// Ruler readings from the sensor back: 264, 428, 590 mm; subtract 25 mm.
#define BALL_TOP_DISTANCE_MM 239U
#define BALL_MIDDLE_DISTANCE_MM 403U
#define BALL_BOTTOM_DISTANCE_MM 565U
#define BALL_TARGET_TOLERANCE_MM 30U
#define BALL_TOP_ADC 2915U       // Midpoint of measured 2900-2930.
#define BALL_MIDDLE_ADC 2380U    // Midpoint of measured 2370-2390.
#define BALL_BOTTOM_ADC 1950U   // Midpoint of corrected measurement 1940-1960.

// Ball-target acceptance bands confirmed on hardware, 2026-11-29. Endpoints included.
// Use raw ADC for target acceptance; these bands are not an exact +/-3 cm conversion.
// Top: white / PE10. Middle: green / PE12. Bottom: blue / PE14.
// Shared by the target LED test and game deadline/holding checks.
#define BALL_TOP_ACCEPT_ADC_MIN 2500U
#define BALL_TOP_ACCEPT_ADC_MAX 3200U
#define BALL_MIDDLE_ACCEPT_ADC_MIN 2250U
#define BALL_MIDDLE_ACCEPT_ADC_MAX 2450U
#define BALL_BOTTOM_ACCEPT_ADC_MIN 1700U
#define BALL_BOTTOM_ACCEPT_ADC_MAX 2100U
#define BALL_ADC_FILTER_SAMPLES 5U // Discard highest/lowest, average remaining readings.
#define BALL_TARGET_CONFIRM_SAMPLES 3U // Three consecutive checks before changing inside/outside status.


#define SENSOR_CHECK_INTERVAL_US 10000U
#define HAND_REARM_SAMPLES 10U // Require consecutive valid samples after the hand leaves.
#define BALL_SAMPLE_MAX_GAP_US (2U * SENSOR_CHECK_INTERVAL_US)
// Accept a button press/release only after it stays unchanged for this long.
#ifndef START_BUTTON_DEBOUNCE_US
#define START_BUTTON_DEBOUNCE_US 30000U
#endif

// EE-SX1042: collector pulled up, emitter grounded; blocked light gives HIGH.
#define MOTOR_SENSOR_BLOCKED 1U

// Yellow fan wire on PD12, internal pull-up; EXTI line 12 counts rising edges.
#ifndef FAN_TACH_CONNECTED
#define FAN_TACH_CONNECTED 1U
#endif
#define FAN_TACH_PULSES_PER_REVOLUTION 2U
#define FAN_TACH_INTERVAL_US 50000U

#if FAN_TACH_INTERVAL_US < 1000U || FAN_TACH_PULSES_PER_REVOLUTION == 0U
#error "Tach interval must be at least 1 ms and pulses per revolution must be positive."
#endif


#endif
