#include "observer.h"
#include "control_config.h"
#include "calibration.h"
#include "model.h"
#include "optim.h"
#include <math.h>
#include <string.h>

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

static void kf_update_states(const float x_pred[], const float x_dot_pred[], float p11[], float p12[], float p22[], const float z[], const float R[], float x_val[], float x_dot[], const int count)
{
    for (int i = 0; i < count; i++)
    {
        kf_update_scalar(&x_val[i], &x_dot[i], &p11[i], &p12[i], &p22[i], x_pred[i], x_dot_pred[i], z[i], R[i]);
    }
}

static void kf_predict_states(float x_pred[], float x_dot_pred[], const float x_val[], const float x_dot[], float p11[], float p12[], float p22[],
                       const float q_val[], const float q_dot[], const float Ts, const int count)
{
    for (int i = 0; i < count; i++)
    {
        kf_predict_scalar(&x_pred[i], &x_dot_pred[i], &p11[i], &p12[i], &p22[i], x_val[i], x_dot[i], q_val[i], q_dot[i], Ts);
    }
}

// ===== MODEL-BASED KALMAN FILTER (OBS_MODEL_KF) =====
// The simulation's mkf_update (converter_control/controller/control_task.m, ObserverMethod "ModelKalman") with the load
// current as a state (ModelKalmanLoad "RandomWalk": no load identification needed) and without the sensor filters'
// states (ModelKalmanSensor false; no difference in closed loop, 2026-12-18) nor the rectifier models.
// States in adc_signal_t order: IL1..3, V_LOW, V_HIGH, I_load (I_HIGH; in Buck the load current on LV).

#define MKF_N SIG_COUNT
#define MKF_I_LOAD SIG_I_HIGH
#if PWM_MODE == PWM_MODE_BUCK
#define MKF_Z (SIG_COUNT - 1) // I_HIGH is not a state there
#else
#define MKF_Z Z_COUNT
#endif

static void mkf_start(control_state_t *s, const control_params_t *p, const float z[SIG_COUNT])
{
    observer_state_t *o = &s->obs;
    // Load current from the balance in steady state: what the legs put into the load's side
    float I_load = 0.0f;
    for (int i = 0; i < PHASES_COUNT; i++)
        I_load += z[i] * load_fraction(s->duty_bot, s->duty_top, i);
    o->I_load = I_load;

    memset(o->P, 0, sizeof(o->P));
    for (int i = 0; i < MKF_N; i++)
        o->P[i][i] = i == MKF_I_LOAD ? 1.0f : p->mkf_r[i] * p->mkf_r[i];
}

static void mkf_update(control_state_t *s, const control_params_t *p, const float z[SIG_COUNT], bool start)
{
    observer_state_t *o = &s->obs;
    float x[MKF_N];
    memcpy(x, start ? z : o->x_pred, sizeof(x));
    x[MKF_I_LOAD] = o->I_load;

    // One measurement at a time (independent noises: the same as all at once, without a matrix inverse)
    for (int m = 0; m < MKF_Z && !start; m++)
    {
        float Pm[MKF_N];
        memcpy(Pm, o->P[m], sizeof(Pm)); // row m = column m
        const float S = Pm[m] + p->mkf_r[m] * p->mkf_r[m];
        const float innov = z[m] - x[m];
        for (int i = 0; i < MKF_N; i++)
        {
            const float K = Pm[i] / S;
            x[i] += K * innov;
            for (int j = 0; j < MKF_N; j++)
                o->P[i][j] -= K * Pm[j];
        }
    }
    o->I_load = x[MKF_I_LOAD];

    // Derivatives: differences of the estimates, which include the corrections (the model's own derivative would make
    // the identifications regress on its prediction)
    float x_old[SIG_COUNT];
    memcpy(x_old, s->x_hat, sizeof(x_old));
    memcpy(s->x_hat, x, sizeof(float) * (SIG_V_HIGH + 1));
#if PWM_MODE == PWM_MODE_BUCK
    s->x_hat[SIG_I_HIGH] = model_estimate_i_high(s->x_hat, s->duty_bot, s->duty_top, 0.0f, p->C);
#else
    s->x_hat[SIG_I_HIGH] = o->I_load;
#endif
    for (int i = 0; i < SIG_COUNT && !start; i++)
        s->x_dot_hat[i] = (s->x_hat[i] - x_old[i]) / p->Ts;
}

static void mkf_predict(control_state_t *s, const control_params_t *p)
{
    enum { M = MKF_N + 1 };
    observer_state_t *o = &s->obs;

    // x' = A x + b, discretized with the duty of the next period: E = exp([A b; 0 0] Ts) = I + B (I + B/2 (I + B/3 ...)).
    // Ts is close to the LC period (80 uH, 12 mF: |eig(B)| up to 1.8 at 1 kHz), so the series needs 12 terms (error
    // 6e-6; with 3 the filter was wrong); B has 16 elements that are not 0, the others are skipped
    float B[M][M], E[M][M] = {{0.0f}}, T[M][M];
    model_matrix(B, s->duty_bot, s->duty_top, p->L, s->theta_sys, p->C, p->VI, p->R_igbt, p->R_diode);
    for (int i = 0; i < M; i++)
        E[i][i] = 1.0f;
    for (int k = 12; k >= 1; k--)
    {
        memset(T, 0, sizeof(T));
        for (int i = 0; i < M; i++)
        {
            T[i][i] = 1.0f;
            for (int l = 0; l < M; l++)
            {
                if (B[i][l] == 0.0f)
                    continue;
                const float b = B[i][l] * p->Ts / k;
                for (int j = 0; j < M; j++)
                    T[i][j] += b * E[l][j];
            }
        }
        memcpy(E, T, sizeof(E));
    }

    float x[M];
    memcpy(x, s->x_hat, sizeof(s->x_hat));
    x[MKF_I_LOAD] = o->I_load;
    x[MKF_N] = 1.0f;
    for (int i = 0; i < MKF_N; i++)
        o->x_pred[i] = dot_product(E[i], x, M);

    // P = E P E' + Q
    float EP[MKF_N][MKF_N];
    for (int i = 0; i < MKF_N; i++)
        for (int j = 0; j < MKF_N; j++)
            EP[i][j] = dot_product(E[i], o->P[j], MKF_N); // P symmetric
    for (int i = 0; i < MKF_N; i++)
        for (int j = 0; j <= i; j++)
            o->P[i][j] = o->P[j][i] = dot_product(EP[i], E[j], MKF_N) + (i == j ? p->mkf_q[i] * p->mkf_q[i] : 0.0f);

    for (int i = 0; i < MKF_N; i++) // telemetry
    {
        o->p11[i] = o->P[i][i];
        o->p12[i] = 0.0f;
        o->p22[i] = 0.0f;
    }
}

// ===== OBSERVER SELECTION =====

void observer_start(control_state_t *s, const control_params_t *p, observer_type_t type, const float z[SIG_COUNT])
{
    observer_state_t *o = &s->obs;
    o->type = type;
    // The prediction starts at the measurement (from 0 the first derivative estimate is ~z/Ts and the identification
    // took its first, lasting Adam step on it; as the simulation) and at the derivative estimated so far
    memcpy(o->x_pred, z, sizeof(o->x_pred));
    memcpy(o->x_dot_pred, s->x_dot_hat, sizeof(o->x_dot_pred));
    for (int i = 0; i < SIG_COUNT; i++)
    {
        o->p11[i] = type == OBS_KF ? 1.0f : 0.0f;
        o->p12[i] = 0.0f;
        o->p22[i] = type == OBS_KF ? 1.0f : 0.0f;
    }
    if (type == OBS_MODEL_KF)
        mkf_start(s, p, z);
}

void observer_update(control_state_t *s, const control_params_t *p, const float z[SIG_COUNT], bool start)
{
    observer_state_t *o = &s->obs;
    switch ((observer_type_t)o->type)
    {
    case OBS_KF:
        kf_update_states(o->x_pred, o->x_dot_pred, o->p11, o->p12, o->p22, z, p->R_meas, s->x_hat, s->x_dot_hat, SIG_COUNT);
        break;
    case OBS_MODEL_KF:
        mkf_update(s, p, z, start);
        break;
    case OBS_NONE:
    default:
        // Unknown observer -> the measurements
        for (int i = 0; i < SIG_COUNT; i++)
        {
            if (!start)
                s->x_dot_hat[i] = (z[i] - s->x_hat[i]) / p->Ts;
            s->x_hat[i] = z[i];
        }
        break;
    }
}

void observer_predict(control_state_t *s, const control_params_t *p)
{
    observer_state_t *o = &s->obs;
    switch ((observer_type_t)o->type)
    {
    case OBS_KF:
        kf_predict_states(o->x_pred, o->x_dot_pred, s->x_hat, s->x_dot_hat, o->p11, o->p12, o->p22, p->Q_val, p->Q_dot,
                          p->Ts, SIG_COUNT);
        break;
    case OBS_MODEL_KF:
        mkf_predict(s, p);
        break;
    case OBS_NONE:
    default:
        memcpy(o->x_pred, s->x_hat, sizeof(o->x_pred)); // telemetry only
        break;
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