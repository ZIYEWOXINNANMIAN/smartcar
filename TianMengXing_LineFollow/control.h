#ifndef CONTROL_H
#define CONTROL_H
#include <stdint.h>
#include "car_config.h"
typedef struct {
    int32_t ramp;
    int32_t integral;
} SpeedPI;

static inline int32_t limit(int32_t value, int32_t low, int32_t high)
{
    if (value < low) return low;
    if (value > high) return high;
    return value;
}

static inline int32_t magnitude(int32_t value)
{
    return value < 0 ? -value : value;
}

static inline int32_t speed_pi(SpeedPI *pi, int32_t target, int32_t measured,
                               uint32_t dt, uint32_t since_start)
{
    int32_t change = target >= pi->ramp ? ACCEL_RPM_X10_PER_SECOND
                                       : DECEL_RPM_X10_PER_SECOND;
    int32_t step = (int32_t)(change * dt / 1000U);
    pi->ramp += limit(target - pi->ramp, -step, step);
    int32_t error = pi->ramp - measured;
    int32_t feedforward = SPEED_STATIC_FEEDFORWARD + pi->ramp * 100 / MOTOR_NOLOAD_RPM;
    int32_t proportional = error * SPEED_KP_NUMERATOR / 10;
    int32_t candidate = limit(pi->integral + error * (int32_t)dt * SPEED_KI,
                              -MAX_PWM * SPEED_INTEGRAL_SCALE,
                              MAX_PWM * SPEED_INTEGRAL_SCALE);
    int32_t command = feedforward + proportional + candidate / SPEED_INTEGRAL_SCALE;
    if ((command >= 0 && command <= MAX_PWM) ||
        (command > MAX_PWM && error < 0) || (command < 0 && error > 0)) {
        pi->integral = candidate;
    }
    command = feedforward + proportional + pi->integral / SPEED_INTEGRAL_SCALE;
    if (since_start < STARTUP_BOOST_MS && measured < 50 && command < STARTUP_PWM) {
        command = STARTUP_PWM;
    }
    return limit(command, 0, MAX_PWM);
}

/* Bit 0 is channel 1. A set bit means black (lamp off).
 * Center channels 3..6 do not contribute to steering.
 */
static inline int32_t line_pattern_turn(uint32_t mask)
{
    static const int32_t left_strength[4] = {
        0, LINE_TURN_OUTER_PWM, LINE_TURN_INNER_PWM, LINE_TURN_BOTH_PWM
    };
    static const int32_t right_strength[4] = {
        0, LINE_TURN_INNER_PWM, LINE_TURN_OUTER_PWM, LINE_TURN_BOTH_PWM
    };
    int32_t turn = right_strength[(mask >> 6) & 3U] - left_strength[mask & 3U];
    return SENSOR_CH1_IS_LEFT ? turn : -turn;
}
#endif
