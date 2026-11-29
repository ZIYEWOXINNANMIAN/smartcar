#ifndef CAR_CONFIG_H
#define CAR_CONFIG_H
#define MOTOR_A_IS_LEFT 1
#define SENSOR_CH1_IS_LEFT 1
/* 13 cycles/motor revolution, 28:1 gears, quadrature x4. Verify on hardware. */
#define ENCODER_COUNTS_PER_REV 1456U
/* Wheel speeds in RPM multiplied by ten. */
#define STRAIGHT_RPM_X10 350
#define UNCERTAIN_RPM_X10 180
#define MIN_WHEEL_RPM_X10 100
/* Single-loop line PD output in PWM permille, sampled every 5 ms. */
#define LINE_KP 100
#define LINE_KD 300
#define LINE_D_MAX_PWM 60
/* Channel weights from center to the outermost sensor, error scaled by 1000. */
#define LINE_WEIGHT_CENTER 300
#define LINE_WEIGHT_INNER 600
#define LINE_WEIGHT_MIDDLE 1000
#define LINE_WEIGHT_OUTER 1500
#define LINE_BASE_PWM 400
/* Right wheel compensation in PWM permille: 12 adds 1.2 percentage points. */
#define RIGHT_PWM_TRIM 12
#define LINE_MIN_PWM 100
#define LINE_CURVE_ENTER_MS 15U
#define LINE_CURVE_EXIT_MS 180U
#define LINE_CURVE_BASE_PERCENT 65
#define LINE_PWM_PERIOD_MS 10U
#define LINE_PWM_STEP 30 /* Maximum PWM change per line output update. */
#define CONTROL_PERIOD_MS 5U
#define SPEED_PERIOD_MS 20U
#define ACCEL_RPM_X10_PER_SECOND 800
#define DECEL_RPM_X10_PER_SECOND 2000
#define LINE_LOST_STOP_MS 20U
#define AMBIGUOUS_LINE_STOP_MS 300U
#define BUTTON_DEBOUNCE_MS 20U
/* PWM units: 1000 = 100%. No fixed running-duty floor. */
#define MAX_PWM 650
#define STARTUP_PWM 400
#define STARTUP_BOOST_MS 100U
#define ENCODER_STALL_MS 350U
#define MOTOR_NOLOAD_RPM 370
#define SPEED_STATIC_FEEDFORWARD 300
#define SPEED_KP_NUMERATOR 4
#define SPEED_KI 12
#define SPEED_INTEGRAL_SCALE 10000
#define COMMAND_TIMEOUT_MS 100U
#define PWM_STEPS 20U
#endif
