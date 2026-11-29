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

/* Average the weights of all black sensors; bit 0 is channel 1. */
static inline int32_t line_weighted_error(uint32_t mask)
{
    uint32_t center = mask & 0x3CU; /* Channels 3 through 6. */
    if (center != 0U) {
        /* Each side has two outer channels. Follow up to two adjacent
         * black channels out from the center. */
        uint32_t connected = center;
        for (uint32_t i = 0; i < 2U; ++i) {
            connected |= mask & ((connected << 1) | (connected >> 1));
        }
        mask = connected;
    }

    const int32_t weights[8] = {
        -LINE_WEIGHT_OUTER, -LINE_WEIGHT_MIDDLE, -LINE_WEIGHT_INNER,
        -LINE_WEIGHT_CENTER, LINE_WEIGHT_CENTER, LINE_WEIGHT_INNER,
        LINE_WEIGHT_MIDDLE, LINE_WEIGHT_OUTER
    };
    int32_t sum = 0, count = 0;
    for (uint32_t i = 0; i < 8U; ++i) {
        if ((mask & (1U << i)) != 0U) {
            sum += weights[i];
            ++count;
        }
    }
    int32_t error = count != 0 ? sum / count : 0;
    return SENSOR_CH1_IS_LEFT ? error : -error;
}
typedef struct {
    int32_t previous_error;
    int32_t derivative;
} LinePD;

/* Position PD with filtered derivative, sampled every 5 ms. */
static inline int32_t line_pd(LinePD *pd, int32_t error)
{
    pd->derivative += (error - pd->previous_error - pd->derivative) / 4;
    pd->previous_error = error;
    int32_t d_term = limit(LINE_KD * pd->derivative / 1000,
                          -LINE_D_MAX_PWM, LINE_D_MAX_PWM);
    return LINE_KP * error / 1000 + d_term;
}
#endif
