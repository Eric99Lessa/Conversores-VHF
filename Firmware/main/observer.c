#include "observer.h"
#include "config.h"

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

void plant_id_update(plant_id_state_t *state,
                     float theta_sys[PHASES_COUNT][PARAMS_SYS_COUNT],
                     const float x_hat[],
                     const float duty_bot[],
                     const float L[],
                     const float x_dot_model[])
{
    state->step++;
    float bias_corr1 = 1.0f - powf(beta1_sys, state->step * ID_TS);
    float bias_corr2 = 1.0f - powf(beta2_sys, state->step * ID_TS);

    for (int i = 0; i < PHASES_COUNT; i++)
    {
        // Residual
        float phi_IL[PARAMS_SYS_COUNT] = {x_hat[i], (1.0f - duty_bot[i])};
        float y_IL = x_hat[SIG_V_IN] - x_hat[SIG_V_OUT] * (1.0f - duty_bot[i]) - L[i] * x_dot_model[i];

        // Gradient
        float grad[PARAMS_SYS_COUNT];
        compute_gradient_scalar(grad, phi_IL, y_IL, theta_sys[i], PARAMS_SYS_COUNT);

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

void load_id_update(load_id_state_t *state,
                    float theta_load[PARAMS_LOAD_COUNT],
                    const float x_hat[],
                    const float x_dot_hat[])
{
    state->step++;
    float bias_corr1 = 1.0f - powf(beta1_load, state->step * ID_TS);
    float bias_corr2 = 1.0f - powf(beta2_load, state->step * ID_TS);

    // Residual
    float phi_load[2][PARAMS_LOAD_COUNT] = {
        {x_hat[SIG_V_OUT], 1.0f},
        {x_dot_hat[SIG_V_OUT], 0.0f}};

    float y_load[2] = {
        x_hat[SIG_I_OUT],
        x_dot_hat[SIG_I_OUT]};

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