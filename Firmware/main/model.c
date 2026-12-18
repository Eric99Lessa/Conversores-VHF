#include "model.h"
#include "control_types.h"
#include <math.h>
#include <string.h>

float model_estimate_i_high(const float x_hat[], const float duty_bot[], const float duty_top[], const float x_dot_v_high, const float C)
{
    float I_high = 0.0f;

#if PWM_MODE == PWM_MODE_BUCK
    (void)duty_bot;
    (void)C;
    (void)x_dot_v_high;

    for (int i = 0; i < PHASES_COUNT; i++)
        I_high += x_hat[i] * duty_top[i];
#else
    (void)duty_top;

    for (int i = 0; i < PHASES_COUNT; i++)
        I_high += x_hat[i] * (1.0f - duty_bot[i]);
    I_high -= C * x_dot_v_high; // Load current = average bridge current - capacitor current
#endif
    return I_high;
}

// Load current on the side of the model's capacitor: HV in Boost / complementary (I_HIGH, measured or its
// pseudo-measurement), LV in Buck (not a state: current balance C V_LV' = sum(IL) - I_load, as the simulation's
// load_balance)
float model_load_current(const float x_hat[], const float x_dot_hat[], const float C)
{
#if PWM_MODE == PWM_MODE_BUCK
    float I_load = -C * x_dot_hat[SIG_V_LOW];
    for (int i = 0; i < PHASES_COUNT; i++)
        I_load += x_hat[i];
    return I_load;
#else
    (void)x_dot_hat;
    (void)C;
    return x_hat[SIG_I_HIGH];
#endif
}

void model_derivatives(float x_dot_model[], const float x_hat[],
                       const float duty_bot[], const float duty_top[],
                       const float L[], const float theta_sys[][PARAMS_SYS_COUNT],
                       float C, float I_load, float VI, float R_igbt, float R_diode)
{
    // x_dot_model[0..PHASES_COUNT-1] : inductor current derivatives (leg_drops' equation, with the devices since
    //                                  2026-12-15; the complementary mode neglected VD until then)
    // x_dot_model[PHASES_COUNT]      : derivative of the capacitor voltage in the
    //                                  model (V_HV in boost/complementary, V_LV in buck):
    //                                  C V' = sum(legs' current into the capacitor) - I_load (model_load_current)
    x_dot_model[PHASES_COUNT] = 0.0f;

    for (int i = 0; i < PHASES_COUNT; i++)
    {
#if PWM_MODE == PWM_MODE_BOOST
        const float a = 1.0f - duty_bot[i];
        const float s = 1.0f;
        (void)duty_top;
#elif PWM_MODE == PWM_MODE_BUCK
        const float a = duty_top[i];
        const float s = -1.0f;
        (void)duty_bot;
#else
        const float a = duty_top[i];
        const float s = 1.0f;
        (void)duty_bot;
#endif
        float v0, r0, v1, r1;
        leg_drops(theta_sys[i][IDX_VD], VI, R_igbt, R_diode, &v0, &r0, &v1, &r1);
        const float IL = x_hat[i];
        x_dot_model[i] = (s * (x_hat[SIG_V_LOW] - a * x_hat[SIG_V_HIGH]) -
                          (theta_sys[i][IDX_RL] + (1.0f - a) * r0 + a * r1) * IL -
                          ((1.0f - a) * v0 + a * v1)) /
                         L[i];
#if PWM_MODE == PWM_MODE_BUCK
        x_dot_model[PHASES_COUNT] += IL;
#else
        x_dot_model[PHASES_COUNT] += IL * a;
#endif
    }
    x_dot_model[PHASES_COUNT] = (x_dot_model[PHASES_COUNT] - I_load) / C;
}

void model_matrix(float M[SIG_COUNT + 1][SIG_COUNT + 1], const float duty_bot[], const float duty_top[], const float L[],
                  const float theta_sys[][PARAMS_SYS_COUNT], float C, float VI, float R_igbt, float R_diode)
{
#if PWM_MODE == PWM_MODE_BUCK
    const float s = -1.0f;
    const int V_load = SIG_V_LOW;
#else
    const float s = 1.0f;
    const int V_load = SIG_V_HIGH;
#endif
    memset(M, 0, sizeof(float) * (SIG_COUNT + 1) * (SIG_COUNT + 1));
    for (int i = 0; i < PHASES_COUNT; i++)
    {
        const float a = hv_fraction(duty_bot, duty_top, i);
        float v0, r0, v1, r1;
        leg_drops(theta_sys[i][IDX_VD], VI, R_igbt, R_diode, &v0, &r0, &v1, &r1);
        M[i][i] = -(theta_sys[i][IDX_RL] + (1.0f - a) * r0 + a * r1) / L[i];
        M[i][SIG_V_LOW] = s / L[i];
        M[i][SIG_V_HIGH] = -s * a / L[i];
        M[i][SIG_COUNT] = -((1.0f - a) * v0 + a * v1) / L[i];
        M[V_load][i] = load_fraction(duty_bot, duty_top, i) / C;
    }
    M[V_load][SIG_I_HIGH] = -1.0f / C; // I_load
}

void model_power(float P[], const float x_hat[], const float x_dot_model[],
                 const float duty_bot[], const float duty_top[], const float L[], const float theta_sys[][PARAMS_SYS_COUNT],
                 const float C)
{
    float V_Low = x_hat[SIG_V_LOW];
    float V_High = x_hat[SIG_V_HIGH];
    float I_High = x_hat[SIG_I_HIGH];
    float Vout_dot = x_dot_model[PHASES_COUNT];

    P[IDX_P_LOW] = 0.0f;
    P[IDX_P_HIGH] = V_High * I_High;
    P[IDX_P_R] = 0.0f;
    P[IDX_P_D] = 0.0f;
    P[IDX_P_L] = 0.0f;
#if PWM_MODE == PWM_MODE_BUCK
    P[IDX_P_C] = C * V_Low * Vout_dot;
#else
    P[IDX_P_C] = C * V_High * Vout_dot;
#endif

    for (int i = 0; i < PHASES_COUNT; i++)
    {
        float IL = x_hat[i];
        float IL_dot = x_dot_model[i];

        P[IDX_P_LOW] += V_Low * IL;
        P[IDX_P_R] += theta_sys[i][IDX_RL] * IL * IL;
        P[IDX_P_L] += L[i] * IL * IL_dot;

#if PWM_MODE == PWM_MODE_BOOST
        P[IDX_P_D] += theta_sys[i][IDX_VD] * (1.0f - duty_bot[i]) * IL;
#elif PWM_MODE == PWM_MODE_BUCK
        P[IDX_P_D] += theta_sys[i][IDX_VD] * (1.0f - duty_top[i]) * IL;
#endif
    }
}

float model_IL_eq(const float theta_sys[][PARAMS_SYS_COUNT], const float I_load_eq,
                  const float V_LOW, const float I_HIGH, const float V_HIGH_ref)
{
#if PWM_MODE == PWM_MODE_BUCK
    (void)theta_sys;
    (void)V_LOW;
    (void)I_HIGH;
    (void)V_HIGH_ref;

    return I_load_eq / PHASES_COUNT;
#else // PWM_MODE == PWM_MODE_BOOST or PWM_MODE == PWM_MODE_COMPLEMENTARY
    float a = 0.0f;
    float VD = 0.0f;
    for (int i = 0; i < PHASES_COUNT; i++)
    {
        a += theta_sys[i][IDX_RL];
        VD += theta_sys[i][IDX_VD] / PHASES_COUNT;
    }
    float b = -V_LOW * PHASES_COUNT;
#if PWM_MODE == PWM_MODE_BOOST
    float disc_eq = b * b - 4.0f * a * I_load_eq * (VD + V_HIGH_ref);
    float disc_meas = b * b - 4.0f * a * I_HIGH * (VD + V_HIGH_ref);
#else // PWM_MODE == PWM_MODE_COMPLEMENTARY
    float disc_eq = b * b - 4.0f * a * I_load_eq * V_HIGH_ref;
    float disc_meas = b * b - 4.0f * a * I_HIGH * V_HIGH_ref;
#endif
    if (disc_eq > 0.0f)
    {
        return (-b - sqrtf(disc_eq)) / (2.0f * a);
    }
    else if (disc_meas > 0.0f)
    {
        return (-b - sqrtf(disc_meas)) / (2.0f * a);
    }

    return 0.0f;
#endif
}