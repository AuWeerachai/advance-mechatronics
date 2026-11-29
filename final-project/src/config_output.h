#ifndef CONFIG_OUTPUT_H
#define CONFIG_OUTPUT_H

// Ordered fan: Sanyo Denki 9GA0812P4G0011, 12 V, four wires.
// San Ace catalog: model family p. 101; pulse sensor description p. 618.
#define FAN_PWM_FREQUENCY_HZ 25000U
#define FAN_TIMER_CLOCK_HZ 180000000U
#define FAN_PWM_PERIOD_COUNTS (FAN_TIMER_CLOCK_HZ / FAN_PWM_FREQUENCY_HZ)
#define FAN_DUTY_SCALE 1000U
#define FAN_HAND_MIN_DISTANCE_CM 20U
#define FAN_HAND_MAX_DISTANCE_CM 70U

#if FAN_PWM_PERIOD_COUNTS > 65535U || FAN_PWM_PERIOD_COUNTS == 0U
#error "Fan PWM period must fit Timer 1."
#endif
#if FAN_HAND_MAX_DISTANCE_CM <= FAN_HAND_MIN_DISTANCE_CM
#error "Fan hand-distance limits must be increasing."
#endif

// Use Lab 5's 30 kHz motor PWM. Adjust play power after bench testing.
#define MOTOR_TIMER_CLOCK_HZ 180000000U
#define MOTOR_COUNTER_HZ 180000000U
#define MOTOR_PWM_FREQUENCY_HZ 30000U
#define MOTOR_PERIOD_COUNTS (MOTOR_COUNTER_HZ / MOTOR_PWM_FREQUENCY_HZ)
#define MOTOR_DUTY_SCALE 1000U
#ifndef MOTOR_PLAY_POWER
#define MOTOR_PLAY_POWER 0 // Unmeasured speed/direction: keep the arm stopped.
#endif

// LED output counts. Target distances remain game settings.
#define AIR_LED_COUNT 10U
#define TARGET_LED_COUNT 3U

// Serial status output interval.
#define STATUS_PRINT_INTERVAL_US 500000U

#endif
