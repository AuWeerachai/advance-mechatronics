#ifndef CONFIG_SENSOR_H
#define CONFIG_SENSOR_H

#include <stdint.h>

// Lever on PF5, CN12 pin 36. Each end zone covers 30% of measured travel.
#define PUMP_MIN_ADC 2589U
#define PUMP_MAX_ADC 3525U
#define PUMP_END_ZONE_PERCENT 30U
#define PUMP_END_ZONE_ADC ((PUMP_MAX_ADC - PUMP_MIN_ADC) * PUMP_END_ZONE_PERCENT / 100U)
#define PUMP_LOW_ADC  (PUMP_MIN_ADC + PUMP_END_ZONE_ADC)
#define PUMP_HIGH_ADC (PUMP_MAX_ADC - PUMP_END_ZONE_ADC)

// Hand Sharp calibration: hand sensor output on PF4 (CN12 pin 38).
#define SHARP_MIN_DISTANCE_CM 20U
#define SHARP_MAX_DISTANCE_CM 70U
#define SHARP_ADC_20_CM ((uint32_t)3175)
#define SHARP_ADC_26_CM ((uint32_t)2585)
#define SHARP_ADC_30_CM ((uint32_t)2435)
#define SHARP_ADC_40_CM ((uint32_t)1830)
#define SHARP_ADC_45_CM ((uint32_t)1780)
#define SHARP_ADC_50_CM ((uint32_t)1520)
#define SHARP_ADC_55_CM ((uint32_t)1320)
#define SHARP_ADC_60_CM ((uint32_t)1250)
#define SHARP_ADC_65_CM ((uint32_t)1180)
#define SHARP_ADC_70_CM ((uint32_t)1140)
#define SHARP_ADC_MIN ((uint32_t)1130)  // 70cm
#define SHARP_ADC_MAX ((uint32_t)3200)  // 20cm

// Replacement ball Sharp on A0 / PA3. Outer ruler measurements are from its back.
#define BALL_ADC_MIN 1200U
#define BALL_ADC_MAX 3350U
#define BALL_SENSOR_DEPTH_MM 25
#define BALL_ADC_BACK_20_CM 3295 // Measured 3290-3300.
#define BALL_ADC_BACK_70_CM 1250

// Ball sensor calibration at the physical target LEDs.
// Positions are measured from the sensor face to the BALL CENTER.
// Ruler readings from the sensor back: 264, 425, 590 mm; subtract 25 mm.
#define BALL_TOP_DISTANCE_MM 239U
#define BALL_MIDDLE_DISTANCE_MM 400U
#define BALL_BOTTOM_DISTANCE_MM 565U
#define BALL_TARGET_TOLERANCE_MM 20U // Ball must stay within +/-2 cm of the LED to score.
#define BALL_TOP_ADC 2900U
#define BALL_MIDDLE_ADC 2130U // Measured with the fan off and the ball centered on the green LED.
#define BALL_BOTTOM_ADC 1900U

// Previous sensor's raw ADC bands for replaying the older bench experiments.
// Top: white / PE10. Middle: green / PE12. Bottom: blue / PE14.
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
