#include "ti_msp_dl_config.h"
#include "control.h"

/* 0 stopped, 1 running. PWM units are permille. */
#define FORWARD_TEST_LEFT_PWM 400
#define FORWARD_TEST_RIGHT_PWM 433
#define FORWARD_TEST_MS 2000U

volatile uint32_t g_state, g_milliseconds;
volatile uint32_t g_duty_a, g_duty_b;
static volatile uint32_t pwm_command, command_timestamp, run_start;

void SysTick_Handler(void)
{
    static uint32_t phase, fraction_a, fraction_b, pulse_a, pulse_b;
    uint32_t command = pwm_command;
    if (phase == 0U) ++g_milliseconds;
    if (g_state == 1U &&
        (uint32_t)(g_milliseconds - run_start) >= FORWARD_TEST_MS) {
        pwm_command = 0U;
        command = 0U;
        g_duty_a = g_duty_b = 0U;
        g_state = 0U;
    }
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

static void stop_car(void)
{
    publish_pwm(0, 0);
    g_state = 0U;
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

int main(void)
{
    SYSCFG_DL_init();
    /* Established forward direction: IN1 low, PWM on IN2. */
    stop_car();
    SysTick_Config(CPUCLK_FREQ / (1000U * PWM_STEPS));
    for (;;) {
        if (button_press_event()) {
            if (g_state == 1U) {
                stop_car();
            } else {
                run_start = g_milliseconds;
                publish_pwm(FORWARD_TEST_LEFT_PWM, FORWARD_TEST_RIGHT_PWM);
                g_state = 1U;
            }
        }
        command_timestamp = g_milliseconds;
    }
}
