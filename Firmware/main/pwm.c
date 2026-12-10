#include "pwm.h"
#include "driver/mcpwm.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include <math.h>

typedef struct
{
    int gpio_lo;  // A output (bottom switch)
    int gpio_hi;  // B output (top switch)
    int gpio_err; // fault input
    mcpwm_io_signals_t sig_lo;
    mcpwm_io_signals_t sig_hi;
    mcpwm_io_signals_t sig_fault;
    mcpwm_fault_signal_t fault_sel;
} pwm_phase_hw_t;

static const pwm_phase_hw_t phase_hw[3] = {
    {U_L_GPIO, U_U_GPIO, U_ERR_GPIO, MCPWM0A, MCPWM0B, MCPWM_FAULT_0, MCPWM_SELECT_F0},
    {V_L_GPIO, V_U_GPIO, V_ERR_GPIO, MCPWM1A, MCPWM1B, MCPWM_FAULT_1, MCPWM_SELECT_F1},
    {W_L_GPIO, W_U_GPIO, W_ERR_GPIO, MCPWM2A, MCPWM2B, MCPWM_FAULT_2, MCPWM_SELECT_F2},
};

_Static_assert(PHASES_COUNT >= 1 && PHASES_COUNT <= 3,
               "PHASES_COUNT must be between 1 and 3 (one MCPWM timer per phase)");

static void pwm_release_uart0_pins(void)
{
    if (uart_is_driver_installed(UART_NUM_0))
    {
        ESP_ERROR_CHECK(uart_driver_delete(UART_NUM_0));
    }

    ESP_ERROR_CHECK(gpio_reset_pin(GPIO_NUM_1)); // U0TXD
    ESP_ERROR_CHECK(gpio_reset_pin(GPIO_NUM_3)); // U0RXD
}

esp_err_t pwm_setup(void)
{
    pwm_release_uart0_pins();

    // GPIO init: PWM outputs and fault inputs
    uint64_t fault_mask = 0;
    for (int i = 0; i < PHASES_COUNT; i++)
    {
        ESP_ERROR_CHECK(mcpwm_gpio_init(PWM_UNIT, phase_hw[i].sig_lo, phase_hw[i].gpio_lo));
        ESP_ERROR_CHECK(mcpwm_gpio_init(PWM_UNIT, phase_hw[i].sig_hi, phase_hw[i].gpio_hi));
        fault_mask |= 1ULL << phase_hw[i].gpio_err;
    }

    gpio_config_t fault_gpio_conf = {
        .pin_bit_mask = fault_mask,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&fault_gpio_conf));

    for (int i = 0; i < PHASES_COUNT; i++)
    {
        ESP_ERROR_CHECK(mcpwm_gpio_init(PWM_UNIT, phase_hw[i].sig_fault, phase_hw[i].gpio_err));
    }

    // Frequency and initial value
    mcpwm_config_t pwm_cfg = {
        .frequency = PWM_FREQUENCY_HZ,
        .cmpr_a = PWM_INIT_DUTY_PC,
        .cmpr_b = PWM_INIT_DUTY_PC,
        .duty_mode = MCPWM_DUTY_MODE_0,
        .counter_mode = MCPWM_UP_COUNTER,
    };
    for (int i = 0; i < PHASES_COUNT; i++)
    {
        ESP_ERROR_CHECK(mcpwm_init(PWM_UNIT, (mcpwm_timer_t)i, &pwm_cfg));
    }

    // Interleaving: phase i starts its period i/PHASES_COUNT of a period after phase 0 (same
    // order as the simulation and the GSSAM: U at 0, V at T/3, W at 2T/3).
    // timer_val is the counter value (per-mille of the period, 0..999) loaded when timer 0 reaches
    // zero; a timer loaded with 1000 - x reaches zero x/1000 of a period later, so timer i gets
    // (1000*(PHASES_COUNT - i)/PHASES_COUNT) mod 1000: 3 phases -> 0, 667, 333
    mcpwm_set_timer_sync_output(PWM_UNIT, MCPWM_TIMER_0, MCPWM_SWSYNC_SOURCE_TEZ);

    mcpwm_sync_config_t sync_cfg = {
        .sync_sig = MCPWM_SELECT_TIMER0_SYNC,
        .count_direction = MCPWM_TIMER_COUNT_MODE_UP,
    };
    for (int i = 0; i < PHASES_COUNT; i++)
    {
        sync_cfg.timer_val = (1000 * ((PHASES_COUNT - i) % PHASES_COUNT) + PHASES_COUNT / 2) / PHASES_COUNT;
        ESP_ERROR_CHECK(mcpwm_sync_configure(PWM_UNIT, (mcpwm_timer_t)i, &sync_cfg));
    }

    // Dead time (resolution of 100 ns with the default clock)
    for (int i = 0; i < PHASES_COUNT; i++)
    {
#if PWM_MODE == PWM_MODE_COMPLEMENTARY
        ESP_ERROR_CHECK(mcpwm_deadtime_enable(PWM_UNIT, (mcpwm_timer_t)i,
                                              MCPWM_ACTIVE_HIGH_COMPLIMENT_MODE,
                                              PWM_DEADTIME_RED,   // rising edge delay
                                              PWM_DEADTIME_FED)); // falling edge delay
#else
        ESP_ERROR_CHECK(mcpwm_deadtime_disable(PWM_UNIT, (mcpwm_timer_t)i));
#endif
    }

    // Fault handling: force both outputs low on a low-level fault
    for (int i = 0; i < PHASES_COUNT; i++)
    {
        ESP_ERROR_CHECK(mcpwm_fault_init(PWM_UNIT, MCPWM_LOW_LEVEL_TGR, phase_hw[i].fault_sel));
        ESP_ERROR_CHECK(mcpwm_fault_set_cyc_mode(PWM_UNIT, (mcpwm_timer_t)i, phase_hw[i].fault_sel,
                                                 MCPWM_ACTION_FORCE_LOW, MCPWM_ACTION_FORCE_LOW));
    }

    return ESP_OK;
}

void pwm_update_duty(const float duty_bot[PHASES_COUNT], const float duty_top[PHASES_COUNT])
{
#if PWM_MODE == PWM_MODE_BUCK
    (void)duty_bot;
    for (int i = 0; i < PHASES_COUNT; i++)
        mcpwm_set_duty(PWM_UNIT, (mcpwm_timer_t)i, MCPWM_OPR_B, duty_top[i] * 100.0f);
#else // PWM_MODE_BOOST or PWM_MODE_COMPLEMENTARY
    (void)duty_top;
    for (int i = 0; i < PHASES_COUNT; i++)
        mcpwm_set_duty(PWM_UNIT, (mcpwm_timer_t)i, MCPWM_OPR_A, duty_bot[i] * 100.0f);
#endif
}

// Applied duty read back from the MCPWM compare registers: a whole number of timer ticks over PWM_PERIOD_TICKS (the
// duty after mcpwm_set_duty's truncation; the telemetry sends the ticks). The value is the shadow register, applied
// at the next period start (TEZ). Complementary: B is the hardware complement of A (dead time not included).
void pwm_get_duty_applied(float duty_bot[PHASES_COUNT], float duty_top[PHASES_COUNT])
{
    for (int i = 0; i < PHASES_COUNT; i++)
    {
#if PWM_MODE == PWM_MODE_BUCK
        duty_bot[i] = 0.0f;
        duty_top[i] = roundf(mcpwm_get_duty(PWM_UNIT, (mcpwm_timer_t)i, MCPWM_OPR_B) * PWM_PERIOD_TICKS / 100.0f) / PWM_PERIOD_TICKS;
#else
        duty_bot[i] = roundf(mcpwm_get_duty(PWM_UNIT, (mcpwm_timer_t)i, MCPWM_OPR_A) * PWM_PERIOD_TICKS / 100.0f) / PWM_PERIOD_TICKS;
#if PWM_MODE == PWM_MODE_BOOST
        duty_top[i] = 0.0f;
#else
        duty_top[i] = 1.0f - duty_bot[i];
#endif
#endif
    }
}
