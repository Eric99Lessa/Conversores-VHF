#include "control.h"
#include "calibration.h"
#include "adc.h"
#include "pwm.h"
#include "observer.h"
#include "model.h"
#include "optim.h"
#include "math.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "communication.h"
#include "string.h"
#include <stdbool.h>

_Static_assert(IL_OUT_MEAS == 0 || IL_OUT_MEAS == 1,
               "IL_OUT_MEAS must be 0 or 1.");

// ===== CONTROL MODE FUNCTIONS =====

static inline float clamp_val(float val, float val_min, float val_max)
{
    return fmaxf(fminf(val, val_max), val_min);
}

void clamp_array(float theta[], const float theta_min[], const float theta_max[], int n)
{
    for (int j = 0; j < n; j++)
    {
        theta[j] = clamp_val(theta[j], theta_min[j], theta_max[j]);
    }
}

// Anti-windup: integrate the current error only while the duty of the switch that is actually
// driven is inside its limits (the integrator stops while that duty is saturated).
static bool duty_in_range(const float duty_bot[PHASES_COUNT], const float duty_top[PHASES_COUNT], int i)
{
#if PWM_MODE == PWM_MODE_BOOST
    const float d = duty_bot[i]; // only the bottom switch is driven
#else // PWM_MODE_BUCK or PWM_MODE_COMPLEMENTARY: the top switch carries d (d_bot = 1 - d)
    const float d = duty_top[i];
#endif
    return d > DUTY_MIN && d < DUTY_MAX;
}

static void duty_open(float duty_bot[PHASES_COUNT], float duty_top[PHASES_COUNT], const float duty_cmd[PHASES_COUNT])
{
    for (int i = 0; i < PHASES_COUNT; i++)
    {
#if PWM_MODE == PWM_MODE_BOOST
        duty_bot[i] = duty_cmd[i];
        duty_top[i] = 0.0f;

        duty_bot[i] = clamp_val(duty_bot[i], DUTY_MIN, DUTY_MAX);
#elif PWM_MODE == PWM_MODE_BUCK
        duty_bot[i] = 0.0f;
        duty_top[i] = duty_cmd[i];
        duty_top[i] = clamp_val(duty_top[i], DUTY_MIN, DUTY_MAX);
#else // PWM_MODE == PWM_MODE_COMPLEMENTARY
        duty_top[i] = duty_cmd[i];
        duty_top[i] = clamp_val(duty_top[i], DUTY_MIN, DUTY_MAX);
        duty_bot[i] = 1.0f - duty_top[i];
#endif
    }
}

static void duty_cascade(float duty_bot[PHASES_COUNT], float duty_top[PHASES_COUNT], float err_I[PHASES_COUNT], float int_err_I[PHASES_COUNT])
{
    // tau = settling_time/4
    float K_PWM = 1000;
    float Kp_I = 0.0037620295938644 / K_PWM;
    float Ti_I = 5.789223840007358 / 100000;

    for (int i = 0; i < PHASES_COUNT; i++)
    {
        float u_I = Kp_I * (err_I[i] + int_err_I[i] / Ti_I);
#if PWM_MODE == PWM_MODE_BOOST
        duty_bot[i] = u_I;
        duty_bot[i] = clamp_val(duty_bot[i], DUTY_MIN, DUTY_MAX);
#elif PWM_MODE == PWM_MODE_BUCK
        duty_top[i] = u_I;
        duty_top[i] = clamp_val(duty_top[i], DUTY_MIN, DUTY_MAX);
#else // PWM_MODE == PWM_MODE_COMPLEMENTARY
        duty_top[i] = u_I;
        duty_top[i] = clamp_val(duty_top[i], DUTY_MIN, DUTY_MAX);
        duty_bot[i] = 1.0f - duty_top[i];
#endif
    }
}

static void duty_fb_lin(float duty_bot[PHASES_COUNT], float duty_top[PHASES_COUNT], float x[SIG_COUNT], const float L[],
                        float theta_sys[][PARAMS_SYS_COUNT], float err_IL[PHASES_COUNT], float int_err_IL[PHASES_COUNT])
{
    // Gains
    float settling_time = 0.1f;
    // tau = settling_time/4
    float Kp_I = 4 / settling_time;
    float Ti_I = 1000.0f; // Integral time constant

    // Get states
    float V_Low = x[SIG_V_LOW];
    float V_High = x[SIG_V_HIGH];

    for (int i = 0; i < PHASES_COUNT; i++)
    {
        float IL = x[i];
        float u_IL = Kp_I * (err_IL[i] + int_err_IL[i] / Ti_I);
#if PWM_MODE == PWM_MODE_BOOST
        // 1 - (V_Low-IL.*R_L+Kp_I.*L.*(IL-IL_ref))./(VD+V_High)
        float num = V_Low - IL * theta_sys[i][IDX_RL];
        float den = theta_sys[i][IDX_VD] + V_High;
        duty_bot[i] = 1 - (num + L[i] * u_IL) / den;
        duty_bot[i] = clamp_val(duty_bot[i], DUTY_MIN, DUTY_MAX);
#elif PWM_MODE == PWM_MODE_BUCK
        float num = theta_sys[i][IDX_VD] + V_Low + IL * theta_sys[i][IDX_RL];
        float den = theta_sys[i][IDX_VD] + V_High;
        duty_top[i] = (num + L[i] * u_IL) / den;
        duty_top[i] = clamp_val(duty_top[i], DUTY_MIN, DUTY_MAX);
#else // PWM_MODE == PWM_MODE_COMPLEMENTARY
        float num = V_Low - IL * theta_sys[i][IDX_RL];
        float den = V_High;
        duty_top[i] = (num + L[i] * u_IL) / den;
        duty_top[i] = clamp_val(duty_top[i], DUTY_MIN, DUTY_MAX);
        duty_bot[i] = 1 - duty_top[i];
#endif
    }
}

static void get_ref(float *Vout_ref, float *IL_ref, task_params_t *params)
{
    taskENTER_CRITICAL(&params->telem_mux);
    *Vout_ref = params->Vout_ref;
#if OPERATION_MODE == OP_MODE_INTEGRATED
    *IL_ref = params->IL_ref;
#endif
    taskEXIT_CRITICAL(&params->telem_mux);
}

static float get_error(float signal, float reference)
{
    return reference - signal;
}

static void integrate_error_signal(float *integral,
                                   float signal,
                                   float prev_signal,
                                   float Ts)
{
#if INT_METHOD == INT_METHOD_FORWARD
    *integral += Ts * prev_signal;

#elif INT_METHOD == INT_METHOD_BACKWARD
    *integral += Ts * signal;

#elif INT_METHOD == INT_METHOD_TUSTIN
    *integral += 0.5f * Ts * (signal + prev_signal);

#else
#error "Invalid INT_METHOD: use INT_METHOD_FORWARD, INT_METHOD_BACKWARD or INT_METHOD_TUSTIN"
#endif
}

static float get_voltage_error(float *x_hat, float Vout_ref)
{
#if PWM_MODE == PWM_MODE_BUCK
    return get_error(x_hat[SIG_V_LOW], Vout_ref);
#else
    return get_error(x_hat[SIG_V_HIGH], Vout_ref);
#endif
}

// ===== CONTROL TASK =====
void control_task(void *arg)
{
    task_params_t *params = (task_params_t *)arg;

    ESP_ERROR_CHECK(pwm_setup());
    ESP_ERROR_CHECK(adc_setup());

    const float Ts = 1.0f / CONTROL_RATE_HZ;

    const float C = C_nom;
    float L[PHASES_COUNT] = {0.0};
    for (int i = 0; i < PHASES_COUNT; i++)
    {
        L[i] = L_nom;
    }

    float theta_sys[PHASES_COUNT][2] = {0};
    for (int i = 0; i < PHASES_COUNT; i++)
    {
        theta_sys[i][IDX_RL] = RL_nom;
        theta_sys[i][IDX_VD] = VD_nom;
    }

#if PLANT_ID == PLANT_ID_ON
    plant_id_state_t plant_id_state = {0};
#endif

    float theta_load[PARAMS_LOAD_COUNT] = {0};
#if LOAD_ID == LOAD_ID_ON
    load_id_state_t load_id_state = {0};
#endif

    float z[SIG_COUNT] = {0.0}; // Uses SIG_COUNT instead of Z_COUNT due to pseudo-measurement
    float x_pred[SIG_COUNT] = {0.0};
    float x_dot_pred[SIG_COUNT] = {0.0};
    float x_hat[SIG_COUNT] = {0.0};
    float x_dot_hat[SIG_COUNT] = {0.0};
    float x_dot_model[PHASES_COUNT + 1] = {0.0}; // 1 for each current and 1 for output voltage
    float duty_bot[PHASES_COUNT] = {0.0f};
    float duty_top[PHASES_COUNT] = {0.0f};

    float IL_ref = 0.0f;
    float Vout_ref = 0.0f;
    float I_load_ref = 0.0f;
    float err_V = 0.0f;
    float err_V_ant = 0.0f;
    float int_err_V = 0.0f;
    float err_I[PHASES_COUNT] = {0.0};
    float err_I_ant[PHASES_COUNT] = {0.0};
    float int_err_I[PHASES_COUNT] = {0.0};

    float p11[SIG_COUNT] = {1.0};
    float p12[SIG_COUNT] = {0.0};
    float p22[SIG_COUNT] = {1.0};
    const float R[SIG_COUNT] = R_MEAS;
    const float Q_val[SIG_COUNT] = Q_VAL;
    const float Q_dot[SIG_COUNT] = Q_DOT;

    TickType_t last_wake_time = xTaskGetTickCount();

    while (1)
    {
        // Measurements
        adc_read_states(z, Z_COUNT);

        // Estimate unmeasured states
        if (Z_COUNT < SIG_COUNT) // If I_HIGH is not measured, so we estimate it
        {
            z[SIG_I_HIGH] = model_estimate_i_high(x_hat, duty_bot, duty_top, x_dot_hat[SIG_V_HIGH], C);
        }

        // Kalman Filter Update
        kf_update_states(x_pred, x_dot_pred, p11, p12, p22, z, R, x_hat, x_dot_hat, SIG_COUNT);

        // Evaluate derivatives by model
        model_derivatives(x_dot_model, x_hat, duty_bot, duty_top, L, theta_sys, C);

        // Get references
        get_ref(&Vout_ref, &IL_ref, params);

        // Get Voltage error and integrate it
        err_V = get_voltage_error(x_hat, Vout_ref);
        integrate_error_signal(&int_err_V, err_V, err_V_ant, Ts);
        err_V_ant = err_V;

        // Identify plant parameters (RL, VD)
#if PLANT_ID == PLANT_ID_ON
        plant_id_update(&plant_id_state, theta_sys, x_hat, duty_bot, L, x_dot_model);
#endif

        // Identify load parameters (G, IDC)
#if LOAD_ID == LOAD_ID_ON
        load_id_update(&load_id_state, theta_load, x_hat, x_dot_hat);
#endif

        // Compute load current reference
#if LOAD_ID == LOAD_ID_ON
        I_load_ref = theta_load[IDX_G] * Vout_ref + theta_load[IDX_IDC];
#elif PWM_MODE == PWM_MODE_BUCK
        I_load_ref = 0.0f;
        for (int i = 0; i < PHASES_COUNT; i++)
        {
            I_load_ref += x_hat[SIG_IL1 + i];
        }
#else
        I_load_ref = x_hat[SIG_I_HIGH];
#endif

#if OPERATION_MODE != OP_MODE_INTEGRATED // if not integrated, IL_ref was not set yet
        float IL_eq = model_IL_eq(theta_sys, I_load_ref, x_hat[SIG_V_LOW], x_hat[SIG_I_HIGH], Vout_ref);

        float IL_ref = IL_eq;
        if ((control_mode_t)params->ctrl_mode == CTRL_CASCADE)
        {
            float Kp_V = 0.0f; // Proportional gain for voltage control
            float Ti_V = 1.0f; // Integral gain for voltage control
            float u_V = Kp_V * (err_V + int_err_V / Ti_V);
            IL_ref = IL_eq + u_V;
        }
#endif

        for (int i = 0; i < PHASES_COUNT; i++)
        {
            err_I[i] = get_error(x_hat[SIG_IL1 + i], IL_ref);
            if (params->ctrl_mode != CTRL_OPEN)
            {
                if (duty_in_range(duty_bot, duty_top, i))
                {
                    integrate_error_signal(&int_err_I[i], err_I[i], err_I_ant[i], Ts);
                }
            }
            err_I_ant[i] = err_I[i];
        }

        // Compute duty based on selected mode
        switch ((control_mode_t)params->ctrl_mode)
        {
        case CTRL_OPEN:
        {
            float d_cmd[PHASES_COUNT];
            taskENTER_CRITICAL(&params->telem_mux);
            memcpy(d_cmd, (const void *)params->d_cmd, sizeof(d_cmd));
            taskEXIT_CRITICAL(&params->telem_mux);
            duty_open(duty_bot, duty_top, d_cmd);
            break;
        }
        case CTRL_CASCADE:
            duty_cascade(duty_bot, duty_top, err_I, int_err_I);
            break;
        case CTRL_FBLIN:
            duty_fb_lin(duty_bot, duty_top, x_hat, L, theta_sys, err_I, int_err_I);
            break;
        default:
            // Unknown mode -> Keep at 0
            break;
        }

        // Update duty
        pwm_update_duty(duty_bot, duty_top);

        // Predict
        // Note that the prediction step does not depend on Z, so it's the same for load current even if it's not measured
        kf_predict_states(x_pred, x_dot_pred, x_hat, x_dot_hat, p11, p12, p22, Q_val, Q_dot, Ts, SIG_COUNT);

        comm_publish_telemetry(params, x_hat, x_pred, x_dot_hat, x_dot_model,
                               theta_sys, theta_load, duty_bot, duty_top);

        // Delay
        vTaskDelayUntil(&last_wake_time, CONTROL_PERIOD_TICKS);
    }
}