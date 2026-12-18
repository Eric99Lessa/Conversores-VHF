#include "control.h"
#include "control_step.h"
#include "adc.h"
#include "pwm.h"
#include "esp_log.h"
#include "communication.h"
#include "string.h"
#include "esp_cpu.h"
#include "esp_private/esp_clk.h"

// References and commands of this period (written by the SPI task)
static void get_ref(control_refs_t *r, task_params_t *params)
{
    taskENTER_CRITICAL(&params->telem_mux);
    r->ctrl_mode = params->ctrl_mode;
    r->observer = params->observer;
    r->Vout_ref = params->Vout_ref;
    r->IL_ref = params->IL_ref;
    memcpy(r->d_cmd, (const void *)params->d_cmd, sizeof(r->d_cmd));
    taskEXIT_CRITICAL(&params->telem_mux);
}

// ===== CONTROL TASK =====
// The ESP32 side of one control period: ADC -> control_step (control_step.c, hardware-free) -> PWM -> telemetry
void control_task(void *arg)
{
    task_params_t *params = (task_params_t *)arg;

    ESP_ERROR_CHECK(pwm_setup());
    ESP_ERROR_CHECK(adc_setup());

    control_params_t cp;
    control_params_default(&cp);
    static control_state_t cs; // static: kept off the task stack
    control_init(&cs, &cp);
    control_refs_t refs;
    float z[Z_COUNT];

    // Telemetry (comm_publish_telemetry): values of this period; loop time by the CPU cycle counter
    telem_values_t tv = {0};
    uint16_t sample = 0;
    const float cycles_per_us = esp_clk_cpu_freq() / 1e6f;
    uint32_t cyc_prev = esp_cpu_get_ccount();

    TickType_t last_wake_time = xTaskGetTickCount();

    while (1)
    {
        const uint32_t cyc_start = esp_cpu_get_ccount();
        tv.t_period_us = (uint32_t)(cyc_start - cyc_prev) / cycles_per_us;
        cyc_prev = cyc_start;

        // Measurements, references
        adc_read_states(z, tv.adc_raw, Z_COUNT);
        get_ref(&refs, params);

        // Estimation, identification, control law
        control_step(&cs, &cp, &refs, z, &tv);

        // Update duty
        pwm_update_duty(cs.duty_bot, cs.duty_top);
        pwm_get_duty_applied(tv.duty, tv.duty + PHASES_COUNT);

        tv.t_exec_us = (uint32_t)(esp_cpu_get_ccount() - cyc_start) / cycles_per_us;
        comm_publish_telemetry(params, sample++, &tv);

        // Delay
        vTaskDelayUntil(&last_wake_time, CONTROL_PERIOD_TICKS);
    }
}
