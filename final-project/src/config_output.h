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
#define FAN_TACH_MAX_VALID_RPM 7000U // Readings above this are tach noise and are ignored.
// Game start: spin the fan up to this speed before the game clock and air drain start.
// It is also the speed the fan holds when no hand is detected during play.
#define FAN_SPOOL_RPM 4000U
#define FAN_SPOOL_READY_RPM 3900U        // Counts as "at speed" at or above this.
#define FAN_SPOOL_READY_SAMPLES 3U       // Tach readings in a row at speed (50 ms apart).
#define FAN_SPOOL_TIMEOUT_US 15000000U   // Give up and return to WELCOME after this.
#define FAN_COUNTDOWN_US 3500000U        // "3, 2, 1, go" countdown after START; game starts after it.
#define FAN_TACH_MAX_JUMP_RPM 1500U  // Bigger change between two 50 ms readings = noise.
#define FAN_TACH_MAX_REJECTED 3U     // Accept the new speed after this many rejections in a row.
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

// Ball-height PID gains from the three-LED run: Kp, Ki, Kd (cm, seconds, RPM).
// {kp, ki, kd, hover RPM} for each LED level. Hover RPM = fan speed that holds the
// ball still at that LED. The ball needs more air near the bottom of the tube.
// Middle 3950 is the previous single hover value; top and bottom keep the shape of the
// earlier hover measurements (about +110 RPM at the top LED, +350 at the bottom LED).
#define HEIGHT_PID_BOTTOM {32.0f, 9.0f, 9.0f, 4300.0f}
#define HEIGHT_PID_MIDDLE {14.0f, 4.0f, 3.0f, 3950.0f}
#define HEIGHT_PID_TOP {8.0f, 3.0f, 2.5f, 4060.0f}
#define HEIGHT_COMMAND_FILTER_S 0.3f // Smooth zone changes a little; 1.6 s made the ball slow.
#define HEIGHT_SPEED_SAMPLES 7U
#define HEIGHT_SPEED_MIN_SAMPLES 5U
#define HEIGHT_MAX_INTERVAL_US 200000U
#define HEIGHT_INTEGRAL_ERROR_CM 6.0f
#define HEIGHT_TRIM_LIMIT_RPM 450.0f

#if FAN_PWM_PERIOD_COUNTS > 65535U || FAN_PWM_PERIOD_COUNTS == 0U
#error "Fan PWM period must fit Timer 1."
#endif
#if FAN_HAND_MAX_DISTANCE_CM <= FAN_HAND_MIN_DISTANCE_CM
#error "Fan hand-distance limits must be increasing."
#endif

// Clock arm: 30 kHz PWM and the saved encoder calibration.
#define MOTOR_TIMER_CLOCK_HZ 180000000U
#define MOTOR_COUNTER_HZ 180000000U
#define MOTOR_PWM_FREQUENCY_HZ 30000U
#define MOTOR_PERIOD_COUNTS (MOTOR_COUNTER_HZ / MOTOR_PWM_FREQUENCY_HZ)
#define MOTOR_DUTY_SCALE 1000U
#define MOTOR_TRAVEL_COUNTS 106
#define MOTOR_POSITION_INTERVAL_US 10000U
#define MOTOR_STALL_TIMEOUT_US 2000000U
#define MOTOR_MAX_POWER 50 // 5% PWM.
#define MOTOR_REVERSE_PAUSE_US 250000U
#define MOTOR_HOME_TRAVEL_US 10000000U // 180 degrees at 18 degrees per second.
#define MOTOR_HOME_EXTRA_US 5000000U
#define MOTOR_HOME_EXTRA_COUNTS 3
#define MOTOR_POSITION_KP 20.0f
#define MOTOR_POSITION_KD 0.4f

// LED output counts. Target distances remain game settings.
#define AIR_LED_COUNT 10U
#define TARGET_LED_COUNT 3U

// Serial status output interval.
#define STATUS_PRINT_INTERVAL_US 500000U

#endif
