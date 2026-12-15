#include "observer.h"
#include "control_config.h"
#include "calibration.h"
#include "model.h"
#include "optim.h"
#include <math.h>

static void kf_update_scalar(float *x_val, float *x_dot, float *p11, float *p12, float *p22, const float x_pred, const float x_dot_pred, const float z, const float R)
{
    float innov = z - x_pred;
    float S = *p11 + R;  // innovation covariance
    float k1 = *p11 / S; // Kalman gain
    float k2 = *p12 / S; // Kalman gain

    *x_val = x_pred + k1 * innov;
    *x_dot = x_dot_pred + k2 * innov;

    // covariance update
    *p22 -= k2 * (*p12);
    *p12 -= k1 * (*p12);
    *p11 -= k1 * (*p11);
}

static void kf_predict_scalar(float *x_val_p, float *x_dot_p, float *p11, float *p12, float *p22,
                              const float x_val, const float x_dot, const float q_val, const float q_dot, const float Ts)
{
    // State propagation f(x)
    *x_dot_p = x_dot;
    *x_val_p = x_val + Ts * x_dot;

    // Covariance prediction
    *p11 += 2 * Ts * (*p12) + (*p22) * Ts * Ts + q_val;
    *p12 += Ts * (*p22);
    *p22 += q_dot;
}

void kf_update_states(const float x_pred[], const float x_dot_pred[], float p11[], float p12[], float p22[], const float z[], const float R[], float x_val[], float x_dot[], const int count)
{
    for (int i = 0; i < count; i++)
    {
        kf_update_scalar(&x_val[i], &x_dot[i], &p11[i], &p12[i], &p22[i], x_pred[i], x_dot_pred[i], z[i], R[i]);
    }
}

void kf_predict_states(float x_pred[], float x_dot_pred[], const float x_val[], const float x_dot[], float p11[], float p12[], float p22[],
                       const float q_val[], const float q_dot[], const float Ts, const int count)
{
    for (int i = 0; i < count; i++)
    {
        kf_predict_scalar(&x_pred[i], &x_dot_pred[i], &p11[i], &p12[i], &p22[i], x_val[i], x_dot[i], q_val[i], q_dot[i], Ts);
    }
}

#define ID_TS (1.0f / CONTROL_RATE_HZ)
#define ADAM_EPS 1e-8f

#if PLANT_ID == PLANT_ID_ON
// 10x the first rates (0.08, 0.1) since 2026-12-01: at those, VD was still converging after
// 30 s (Matlab, model-based Kalman filter on CasADi and GSSAM runs, converter_control/README.md)
static const float alpha_sys[PARAMS_SYS_COUNT] = {0.8f * ID_TS, 1.0f * ID_TS};
static const float beta1_sys = 0.94f;
static const float beta2_sys = 0.999f;
static const float theta_sys_min[PARAMS_SYS_COUNT] = {RL_MIN, VD_MIN};
static const float theta_sys_max[PARAMS_SYS_COUNT] = {RL_MAX, VD_MAX};

// Regression on the inductor equation (the simulation's plant_id_update, converter_control/controller/control_task.m),
// IL in the control direction as model.c, a = fraction of the period the switch node is on HV:
//   load on HV (Boost, complementary): L IL' = V_LV - a V_HV - RL IL - VD a      -> y = V_LV - a V_HV - L IL'
//   load on LV (Buck):                 L IL' = a V_HV - V_LV - RL IL - VD (1-a)  -> y = a V_HV - V_LV - L IL'
// y = RL IL + VD c, after taking out the known device terms (IGBT threshold, switch resistances: model.h leg_drops,
// #73). IL' is the KF's derivative: the model's (model_derivatives) depends on theta_sys itself and its
// residual is zero.
void plant_id_update(plant_id_state_t *state,
                     float theta_sys[PHASES_COUNT][PARAMS_SYS_COUNT],
                     const float x_hat[],
                     const float x_dot_hat[],
                     const float duty_bot[],
                     const float duty_top[],
                     const float L[],
                     float VI, float R_igbt, float R_diode)
{
    state->step++;
    float bias_corr1 = 1.0f - powf(beta1_sys, state->step * ID_TS);
    float bias_corr2 = 1.0f - powf(beta2_sys, state->step * ID_TS);

    for (int i = 0; i < PHASES_COUNT; i++)
    {
        // Residual
#if PWM_MODE == PWM_MODE_BOOST
        const float a = 1.0f - duty_bot[i];
        (void)duty_top;
#else
        const float a = duty_top[i];
        (void)duty_bot;
#endif
#if PWM_MODE == PWM_MODE_BUCK
        const float c = 1.0f - a;
        const float y_IL = a * x_hat[SIG_V_HIGH] - x_hat[SIG_V_LOW] - L[i] * x_dot_hat[i];
#else
        const float c = a;
        const float y_IL = x_hat[SIG_V_LOW] - a * x_hat[SIG_V_HIGH] - L[i] * x_dot_hat[i];
#endif
        float v0, r0, v1, r1;
        leg_drops(0.0f, VI, R_igbt, R_diode, &v0, &r0, &v1, &r1); // VD = 0: the known part only
        const float y = y_IL - ((1.0f - a) * (v0 + r0 * x_hat[i]) + a * (v1 + r1 * x_hat[i]));
        float phi_IL[PARAMS_SYS_COUNT] = {x_hat[i], c};

        // Gradient
        float grad[PARAMS_SYS_COUNT];
        compute_gradient_scalar(grad, phi_IL, y, theta_sys[i], PARAMS_SYS_COUNT);

        // Adam update
        adam_update(theta_sys[i], state->m[i], state->v[i], grad,
                    alpha_sys, beta1_sys, beta2_sys, ADAM_EPS,
                    bias_corr1, bias_corr2, PARAMS_SYS_COUNT);

        // Clamp
        clamp_array(theta_sys[i], theta_sys_min, theta_sys_max, PARAMS_SYS_COUNT);
    }
}
#endif

#if LOAD_ID == LOAD_ID_ON
// Recalibrated 2026-12-01 (were 1, 100, calibrated for another inductance: with the 80 uH
// inductors G and IDC were not separable and IDC took the whole load current), from the
// model-based Kalman filter tests in Matlab (converter_control/compare_filters)
static const float alpha_load[PARAMS_LOAD_COUNT] = {0.1f * ID_TS, 10.0f * ID_TS};
static const float beta1_load = 0.94f;
static const float beta2_load = 0.99f;
static const float theta_load_min[PARAMS_LOAD_COUNT] = {0.0f, 0.0f};
static const float theta_load_max[PARAMS_LOAD_COUNT] = {G_LOAD_MAX, IDC_LOAD_MAX};
static const float w_load[PARAMS_LOAD_COUNT] = {1.0f, 0.0003f};

// I_load = G V_load + IDC on the load's side (the simulation's load_id_update): HV in Boost / complementary
// (V_HIGH, I_HIGH), LV in Buck (V_LOW, I_load from the current balance, model_load_current)
void load_id_update(load_id_state_t *state,
                    float theta_load[PARAMS_LOAD_COUNT],
                    const float x_hat[],
                    const float x_dot_hat[],
                    const float C)
{
    state->step++;
    float bias_corr1 = 1.0f - powf(beta1_load, state->step * ID_TS);
    float bias_corr2 = 1.0f - powf(beta2_load, state->step * ID_TS);

    // Residual
#if PWM_MODE == PWM_MODE_BUCK
    const int v_load = SIG_V_LOW;
    float I_load_dot = 0.0f;
    for (int i = 0; i < PHASES_COUNT; i++)
        I_load_dot += x_dot_hat[i];
#else
    const int v_load = SIG_V_HIGH;
    const float I_load_dot = x_dot_hat[SIG_I_HIGH];
#endif
    float phi_load[2][PARAMS_LOAD_COUNT] = {
        {x_hat[v_load], 1.0f},
        {x_dot_hat[v_load], 0.0f}};

    float y_load[2] = {
        model_load_current(x_hat, x_dot_hat, C),
        I_load_dot};

    // Gradient
    float grad[PARAMS_LOAD_COUNT];
    compute_gradient(grad, (const float *)phi_load, y_load, theta_load, w_load, 2, PARAMS_LOAD_COUNT);

    // Adam update
    adam_update(theta_load, state->m, state->v, grad,
                alpha_load, beta1_load, beta2_load, ADAM_EPS,
                bias_corr1, bias_corr2, PARAMS_LOAD_COUNT);

    // Clamp
    clamp_array(theta_load, theta_load_min, theta_load_max, PARAMS_LOAD_COUNT);
}
#endif