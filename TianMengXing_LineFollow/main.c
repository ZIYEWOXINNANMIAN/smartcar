#include "ti_msp_dl_config.h"
#include "control.h"

/* 0 stopped, 1 running, 2 line lost, 3 encoder/stall fault,
 * 4 sustained all-black. Press SW2 to retry. */
volatile uint32_t g_state;
volatile uint8_t g_input_level[8], g_black[8];
volatile uint32_t g_black_mask, g_black_count;
volatile int32_t g_line_error, g_filtered_error;
volatile uint32_t g_control_cycles, g_start_rejected, g_milliseconds;
volatile uint32_t g_encoder_a, g_encoder_b;
volatile uint32_t g_encoder_invalid_a, g_encoder_invalid_b;
volatile uint32_t g_encoder_phase_edges[4]; /* EA1, EB1, EA2, EB2 */
volatile int32_t g_rpm_a_x10, g_rpm_b_x10;
volatile int32_t g_target_a_x10, g_target_b_x10;
volatile uint32_t g_duty_a, g_duty_b; /* Permille: 400 = 40%. */
volatile uint32_t g_stall_motor;     /* 1=A, 2=B */
volatile uint32_t g_curve_mode;
volatile int32_t g_pwm_target_a, g_pwm_target_b;
/* Set to 1 while stopped for a straight-line speed-loop bench test. */
volatile uint32_t g_test_mode=0;

typedef struct {
    uint32_t samples;
    int32_t rpm_a_min_x10, rpm_a_max_x10;
    int32_t rpm_b_min_x10, rpm_b_max_x10;
    uint32_t pwm_a_min, pwm_a_max;
    uint32_t pwm_b_min, pwm_b_max;
} BenchStats;
volatile BenchStats g_bench_stats;
volatile uint32_t g_bench_done; /* 1 after a complete five-second window */

typedef struct {
    uint32_t ms;
    int16_t error, rpm_a, rpm_b, target_a, target_b;
    uint16_t duty_a, duty_b;
    uint8_t black_mask, state, curve_mode;
} TraceSample;
volatile TraceSample g_trace[128];
volatile uint32_t g_trace_next, g_trace_count;

static volatile uint32_t pwm_command, command_timestamp;
static SpeedPI pi_a, pi_b;
static LinePD line_controller;
static uint8_t encoder_previous_a, encoder_previous_b;
static uint32_t speed_time, previous_count_a, previous_count_b;
static uint32_t line_pwm_time;
static uint32_t last_motion_a, last_motion_b, run_start;
static uint32_t phase_baseline[4];
static uint32_t lost_ms, ambiguous_ms;
static uint32_t previous_curve_mask, edge_since[2], center_since;
static bool center_seen;

static uint8_t encoder_bits(uint32_t pins, uint32_t a, uint32_t b)
{
    return ((pins & a) != 0U ? 2U : 0U) | ((pins & b) != 0U ? 1U : 0U);
}

void GROUP1_IRQHandler(void)
{
    if (DL_Interrupt_getPendingGroup(DL_INTERRUPT_GROUP_1) != ENCODERS_INT_IIDX) return;
    const uint32_t mask = ENCODERS_EA1_PIN | ENCODERS_EB1_PIN |
                          ENCODERS_EA2_PIN | ENCODERS_EB2_PIN;
    uint32_t pending = DL_GPIO_getEnabledInterruptStatus(GPIOB, mask);
    DL_GPIO_clearInterruptStatus(GPIOB, pending);
    if ((pending & ENCODERS_EA1_PIN) != 0U) ++g_encoder_phase_edges[0];
    if ((pending & ENCODERS_EB1_PIN) != 0U) ++g_encoder_phase_edges[1];
    if ((pending & ENCODERS_EA2_PIN) != 0U) ++g_encoder_phase_edges[2];
    if ((pending & ENCODERS_EB2_PIN) != 0U) ++g_encoder_phase_edges[3];
    uint32_t pins = DL_GPIO_readPins(GPIOB, mask);
    uint8_t a = encoder_bits(pins, ENCODERS_EA1_PIN, ENCODERS_EB1_PIN);
    uint8_t b = encoder_bits(pins, ENCODERS_EA2_PIN, ENCODERS_EB2_PIN);
    uint8_t changed_a = a ^ encoder_previous_a;
    uint8_t changed_b = b ^ encoder_previous_b;
    /* Forward-only control measures valid adjacent quadrature transitions. */
    if (changed_a == 1U || changed_a == 2U) ++g_encoder_a;
    else if (changed_a == 3U) ++g_encoder_invalid_a;
    if (changed_b == 1U || changed_b == 2U) ++g_encoder_b;
    else if (changed_b == 3U) ++g_encoder_invalid_b;
    encoder_previous_a = a;
    encoder_previous_b = b;
}

void SysTick_Handler(void)
{
    static uint32_t phase, fraction_a, fraction_b, pulse_a, pulse_b;
    uint32_t command = pwm_command;
    if (phase == 0U) ++g_milliseconds;
    if ((uint32_t)(g_milliseconds - command_timestamp) > COMMAND_TIMEOUT_MS) command = 0U;
    if (phase == 0U) {
        /* Fractional widths give fine average duty without a 100 kHz ISR. */
        fraction_a += (command & 0xFFFFU) * PWM_STEPS;
        fraction_b += (command >> 16) * PWM_STEPS;
        pulse_a = fraction_a / 1000U;
        pulse_b = fraction_b / 1000U;
        fraction_a %= 1000U;
        fraction_b %= 1000U;
    }
    if (command == 0U) pulse_a = pulse_b = fraction_a = fraction_b = 0U;
    if (phase < pulse_a) DL_GPIO_setPins(MOTOR_A_PORT, MOTOR_A_AIN2_PIN);
    else DL_GPIO_clearPins(MOTOR_A_PORT, MOTOR_A_AIN2_PIN);
    if (phase < pulse_b) DL_GPIO_setPins(MOTOR_B_PORT, MOTOR_B_BIN2_PIN);
    else DL_GPIO_clearPins(MOTOR_B_PORT, MOTOR_B_BIN2_PIN);
    if (++phase == PWM_STEPS) phase = 0U;
}

static void publish_pwm(int32_t a, int32_t b)
{
    g_duty_a = (uint32_t)limit(a, 0, MAX_PWM);
    g_duty_b = (uint32_t)limit(b, 0, MAX_PWM);
    command_timestamp = g_milliseconds;
    pwm_command = g_duty_a | (g_duty_b << 16);
}

static void stop_car(uint32_t reason)
{
    g_state = reason;
    g_target_a_x10 = g_target_b_x10 = 0;
    g_pwm_target_a = g_pwm_target_b = 0;
    pi_a = (SpeedPI){0};
    pi_b = (SpeedPI){0};
    publish_pwm(0, 0);
}

static void sample_line(void)
{
    uint32_t a = DL_GPIO_readPins(GPIOA, 0xFFFFFFFFU);
    uint32_t b = DL_GPIO_readPins(GPIOB, 0xFFFFFFFFU);
    const uint32_t levels[8] = {
        b & DL_GPIO_PIN_25, a & DL_GPIO_PIN_25,
        a & DL_GPIO_PIN_24, b & DL_GPIO_PIN_24,
        a & DL_GPIO_PIN_15, b & DL_GPIO_PIN_26,
        b & DL_GPIO_PIN_27, a & DL_GPIO_PIN_31
    };
    uint32_t count = 0, mask = 0;
    for (uint32_t i = 0; i < 8U; ++i) {
        bool black = levels[i] == 0U;
        g_input_level[i] = black ? 0U : 1U;
        g_black[i] = black ? 1U : 0U;
        if (black) {
            mask |= 1U << i;
            ++count;
        }
    }
    g_black_mask = mask;
    g_black_count = count;
    if (count > 0U && count < 8U) {
        g_line_error = line_weighted_error(mask);
    }
}

static bool button_press_event(void)
{
    static bool stable = true, candidate = true, armed;
    static uint32_t since;
    bool pressed = DL_GPIO_readPins(BUTTON_PORT, BUTTON_SW2_PIN) == 0U;
    if (pressed != candidate) { candidate = pressed; since = g_milliseconds; }
    if (pressed == stable || (uint32_t)(g_milliseconds - since) < BUTTON_DEBOUNCE_MS) return false;
    stable = pressed;
    if (!pressed) { armed = true; return false; }
    if (armed) { armed = false; return true; }
    return false;
}

static void start_car(void)
{
    g_bench_stats = (BenchStats){0};
    g_bench_done = 0U;
    pi_a = (SpeedPI){.ramp = MIN_WHEEL_RPM_X10};
    pi_b = (SpeedPI){.ramp = MIN_WHEEL_RPM_X10};
    run_start = g_milliseconds;
    line_pwm_time = run_start;
    g_curve_mode = 0U;
    previous_curve_mask = 0U;
    center_seen = false;
    line_controller = (LinePD){.previous_error = g_line_error};
    last_motion_a = last_motion_b = run_start;
    lost_ms = ambiguous_ms = 0U;
    g_stall_motor = 0U;
    for (uint32_t i = 0; i < 4U; ++i) phase_baseline[i] = g_encoder_phase_edges[i];
    g_trace_next = g_trace_count = 0U;
    g_state = 1U;
}

static void update_curve_mode(uint32_t now)
{
    const uint32_t edge_bits[] = {1U << 1, 1U << 6}; /* Channels 2 and 7. */
    uint32_t mask = g_black_mask;
    uint32_t edge_mask = g_black_count < 8U ? mask : 0U;

    for (uint32_t i = 0; i < 2U; ++i) {
        uint32_t bit = edge_bits[i];
        if ((edge_mask & bit) == 0U) continue;
        if ((previous_curve_mask & bit) == 0U) edge_since[i] = now;
        if ((uint32_t)(now - edge_since[i]) >= LINE_CURVE_ENTER_MS) g_curve_mode = 1U;
    }
    previous_curve_mask = edge_mask;

    bool center_only = mask != 0U && (mask & 0xC3U) == 0U;
    if (center_only) {
        if (!center_seen) center_since = now;
        if ((uint32_t)(now - center_since) >= LINE_CURVE_EXIT_MS) g_curve_mode = 0U;
    }
    center_seen = center_only;
}

static void update_line_targets(void)
{
    if (g_test_mode == 1U) {
        g_curve_mode = 0U;
        g_target_a_x10 = g_target_b_x10 = STRAIGHT_RPM_X10;
        return;
    }
    lost_ms = g_black_count == 0U ? lost_ms + CONTROL_PERIOD_MS : 0U;
    ambiguous_ms = g_black_count == 8U ? ambiguous_ms + CONTROL_PERIOD_MS : 0U;
    if (lost_ms >= LINE_LOST_STOP_MS) { stop_car(2U); return; }
    if (ambiguous_ms >= AMBIGUOUS_LINE_STOP_MS) { stop_car(4U); return; }
    update_curve_mode(g_milliseconds);
    int32_t left_base = LINE_BASE_PWM;
    int32_t right_base = LINE_BASE_PWM + RIGHT_PWM_TRIM;
    if (g_curve_mode != 0U) {
        left_base = left_base * LINE_CURVE_BASE_PERCENT / 100;
        right_base = right_base * LINE_CURVE_BASE_PERCENT / 100;
    }
    int32_t turn = line_pd(&line_controller, g_line_error);
    int32_t turn_limit = limit(left_base - LINE_MIN_PWM, 0, right_base - LINE_MIN_PWM);
    turn_limit = limit(turn_limit, 0, MAX_PWM - left_base);
    turn_limit = limit(turn_limit, 0, MAX_PWM - right_base);
    turn = limit(turn, -turn_limit, turn_limit);
    int32_t left = left_base + turn;
    int32_t right = right_base - turn;
    g_filtered_error = g_line_error;
    if (g_black_count == 0U || g_black_count == 8U) {
        left = limit(left, LINE_MIN_PWM, left_base);
        right = limit(right, LINE_MIN_PWM, right_base);
    }
    g_target_a_x10 = g_target_b_x10 = 0; /* No RPM setpoint in direct PWM mode. */
    g_pwm_target_a = MOTOR_A_IS_LEFT ? left : right;
    g_pwm_target_b = MOTOR_A_IS_LEFT ? right : left;
}

static void record_bench_stats(uint32_t now)
{
    uint32_t elapsed = now - run_start;
    if (g_test_mode != 1U || elapsed < 2000U) return;
    if (elapsed >= 7000U) {
        g_bench_done = g_bench_stats.samples > 0U ? 1U : 0U;
        stop_car(0U);
        return;
    }
    if (g_bench_stats.samples == 0U) {
        g_bench_stats.rpm_a_min_x10 = g_bench_stats.rpm_a_max_x10 = g_rpm_a_x10;
        g_bench_stats.rpm_b_min_x10 = g_bench_stats.rpm_b_max_x10 = g_rpm_b_x10;
        g_bench_stats.pwm_a_min = g_bench_stats.pwm_a_max = g_duty_a;
        g_bench_stats.pwm_b_min = g_bench_stats.pwm_b_max = g_duty_b;
    }
    if (g_rpm_a_x10 < g_bench_stats.rpm_a_min_x10) g_bench_stats.rpm_a_min_x10 = g_rpm_a_x10;
    if (g_rpm_a_x10 > g_bench_stats.rpm_a_max_x10) g_bench_stats.rpm_a_max_x10 = g_rpm_a_x10;
    if (g_rpm_b_x10 < g_bench_stats.rpm_b_min_x10) g_bench_stats.rpm_b_min_x10 = g_rpm_b_x10;
    if (g_rpm_b_x10 > g_bench_stats.rpm_b_max_x10) g_bench_stats.rpm_b_max_x10 = g_rpm_b_x10;
    if (g_duty_a < g_bench_stats.pwm_a_min) g_bench_stats.pwm_a_min = g_duty_a;
    if (g_duty_a > g_bench_stats.pwm_a_max) g_bench_stats.pwm_a_max = g_duty_a;
    if (g_duty_b < g_bench_stats.pwm_b_min) g_bench_stats.pwm_b_min = g_duty_b;
    if (g_duty_b > g_bench_stats.pwm_b_max) g_bench_stats.pwm_b_max = g_duty_b;
    ++g_bench_stats.samples;
}

static void update_speed(void)
{
    /* Read after start_car so elapsed time cannot underflow at startup. */
    uint32_t now = g_milliseconds;
    uint32_t dt = now - speed_time;
    if (dt < SPEED_PERIOD_MS) return;
    speed_time = now;
    uint32_t a = g_encoder_a, b = g_encoder_b;
    uint32_t delta_a = a - previous_count_a;
    uint32_t delta_b = b - previous_count_b;
    previous_count_a = a;
    previous_count_b = b;
    int32_t rpm_a = (int32_t)(limit((int32_t)delta_a, 0, 1000) * 600000U /
                              (ENCODER_COUNTS_PER_REV * dt));
    int32_t rpm_b = (int32_t)(limit((int32_t)delta_b, 0, 1000) * 600000U /
                              (ENCODER_COUNTS_PER_REV * dt));
    g_rpm_a_x10 += (rpm_a - g_rpm_a_x10) / 2;
    g_rpm_b_x10 += (rpm_b - g_rpm_b_x10) / 2;
    if (g_state != 1U) return;
    if ((uint32_t)(now - run_start) >= ENCODER_STALL_MS) {
        for (uint32_t i = 0; i < 4U; ++i) {
            if ((uint32_t)(g_encoder_phase_edges[i] - phase_baseline[i]) < 2U) {
                g_stall_motor = i < 2U ? 1U : 2U;
                stop_car(3U);
                return;
            }
        }
    }
    if (delta_a != 0U) last_motion_a = now;
    if (delta_b != 0U) last_motion_b = now;
    if ((uint32_t)(now - last_motion_a) >= ENCODER_STALL_MS ||
        (uint32_t)(now - last_motion_b) >= ENCODER_STALL_MS) {
        g_stall_motor = (uint32_t)(now - last_motion_a) >= ENCODER_STALL_MS ? 1U : 2U;
        stop_car(3U);
        return;
    }
    if (dt > COMMAND_TIMEOUT_MS) { stop_car(3U); return; }
    if (g_test_mode == 1U) {
        publish_pwm(speed_pi(&pi_a, g_target_a_x10, g_rpm_a_x10, dt, now - run_start),
                    speed_pi(&pi_b, g_target_b_x10, g_rpm_b_x10, dt, now - run_start));
    }
    record_bench_stats(now);
}

static void update_line_pwm(void)
{
    uint32_t now = g_milliseconds;
    if ((uint32_t)(now - line_pwm_time) < LINE_PWM_PERIOD_MS) return;
    line_pwm_time = now;

    int32_t duty_a = (int32_t)g_duty_a;
    int32_t duty_b = (int32_t)g_duty_b;
    publish_pwm(duty_a + limit(g_pwm_target_a - duty_a, -LINE_PWM_STEP, LINE_PWM_STEP),
                duty_b + limit(g_pwm_target_b - duty_b, -LINE_PWM_STEP, LINE_PWM_STEP));
}

static void record_trace(void)
{
    uint32_t i = g_trace_next;
    g_trace[i].ms = g_milliseconds;
    g_trace[i].error = (int16_t)g_filtered_error;
    g_trace[i].rpm_a = (int16_t)g_rpm_a_x10;
    g_trace[i].rpm_b = (int16_t)g_rpm_b_x10;
    g_trace[i].target_a = (int16_t)g_target_a_x10;
    g_trace[i].target_b = (int16_t)g_target_b_x10;
    g_trace[i].duty_a = (uint16_t)g_duty_a;
    g_trace[i].duty_b = (uint16_t)g_duty_b;
    g_trace[i].black_mask = (uint8_t)g_black_mask;
    g_trace[i].state = (uint8_t)g_state;
    g_trace[i].curve_mode = (uint8_t)g_curve_mode;
    g_trace_next = (i + 1U) % 128U;
    if (g_trace_count < 128U) ++g_trace_count;
}

int main(void)
{
    SYSCFG_DL_init();
    uint32_t pins = DL_GPIO_readPins(GPIOB, 0xFFFFFFFFU);
    encoder_previous_a = encoder_bits(pins, ENCODERS_EA1_PIN, ENCODERS_EB1_PIN);
    encoder_previous_b = encoder_bits(pins, ENCODERS_EA2_PIN, ENCODERS_EB2_PIN);
    DL_GPIO_clearInterruptStatus(GPIOB, ENCODERS_EA1_PIN | ENCODERS_EB1_PIN |
                                       ENCODERS_EA2_PIN | ENCODERS_EB2_PIN);
    NVIC_SetPriority(ENCODERS_INT_IRQN, 1U);
    NVIC_EnableIRQ(ENCODERS_INT_IRQN);
    stop_car(0U);
    SysTick_Config(CPUCLK_FREQ / (1000U * PWM_STEPS));
    uint32_t last_control = g_milliseconds;
    for (;;) {
        uint32_t now = g_milliseconds;
        if ((uint32_t)(now - last_control) < CONTROL_PERIOD_MS) continue;
        last_control = now;
        uint32_t previous_state = g_state;
        sample_line();
        if (button_press_event()) {
            if (g_state == 1U) stop_car(0U);
            else if (g_test_mode == 1U || (g_black_count > 0U && g_black_count < 8U)) start_car();
            else ++g_start_rejected;
        }
        if (g_state == 1U) update_line_targets();
        update_speed();
        if (g_state == 1U && g_test_mode != 1U) update_line_pwm();
        command_timestamp = g_milliseconds;
        ++g_control_cycles;
        if ((previous_state == 1U && g_state != 1U) ||
            (g_state == 1U && g_control_cycles % 4U == 0U)) record_trace();
    }
}
