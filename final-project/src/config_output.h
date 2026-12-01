#ifndef CONFIG_OUTPUT_H
#define CONFIG_OUTPUT_H

// Ordered fan: Sanyo Denki 9GA0812P4G0011, 12 V, four wires.
// San Ace catalog: model family p. 101; pulse sensor description p. 618.
#define FAN_PWM_FREQUENCY_HZ 25000U
#define FAN_TIMER_CLOCK_HZ 180000000U
#define FAN_PWM_PERIOD_COUNTS (FAN_TIMER_CLOCK_HZ / FAN_PWM_FREQUENCY_HZ)
#define FAN_DUTY_SCALE 1000U
#define FAN_GAME_START_RPM 3900U // Use the measured fan curve to select the starting PWM.
#define FAN_HAND_MIN_DISTANCE_CM 20U
#define FAN_HAND_MAX_DISTANCE_CM 54U

// Bench measurements: 20% PWM gave about 600 RPM; 100% gave about 6400 RPM.
#define FAN_MIN_RUNNING_RPM 600U
#define FAN_MAX_RPM 6400U
// Initial PWM estimate from the measured fan curve, before feedback correction.
#define FAN_CALIBRATION_RPM {600U, 1280U, 1800U, 3200U, 3660U, 5100U, 6400U}
#define FAN_CALIBRATION_DUTY {200U, 250U, 300U, 440U, 500U, 690U, 1000U}
// PID corrections use duty units out of 1000.
#define FAN_KP_DIVISOR 4
#define FAN_KI_DIVISOR 12500 // Integral uses RPM error multiplied by elapsed milliseconds.
#define FAN_KD_DIVISOR 1000 // Derivative uses measured RPM change per second.
#define FAN_INTEGRAL_MAX_RPM_CHANGE 200 // Accumulate I only once speed changes slowly (RPM/s).
#define FAN_LARGE_TARGET_CHANGE_RPM 320U
#define FAN_INTEGRAL_WAIT_US 1000000U // Let tach readings catch up after a large target change.
#define FAN_RPM_DEADBAND 30
#define FAN_CONTROL_MAX_INTERVAL_MS 1000U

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
#define MOTOR_PLAY_POWER 0 // Speed not calibrated: keep the arm stopped.
#endif

// LED output counts. Target distances remain game settings.
#define AIR_LED_COUNT 10U
#define TARGET_LED_COUNT 3U

// Serial status output interval.
#define STATUS_PRINT_INTERVAL_US 500000U

#endif
