#include "model.h"
#include "types.h"
#include "math.h"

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

void model_derivatives(float x_dot_model[], const float x_hat[],
                       const float duty_bot[], const float duty_top[],
                       const float L[], const float theta_sys[][PARAMS_SYS_COUNT],
                       float C)
{
    // x_dot_model[0..PHASES_COUNT-1] : inductor current derivatives
    // x_dot_model[PHASES_COUNT]      : derivative of the capacitor voltage in the
    //                                  model (V_HIGH in boost/complementary, V_LOW in buck)
    x_dot_model[PHASES_COUNT] = 0.0f;

#if PWM_MODE == PWM_MODE_BOOST
    (void)duty_top;

    for (int i = 0; i < PHASES_COUNT; i++)
    {
        x_dot_model[i] = (x_hat[SIG_V_LOW] - theta_sys[i][IDX_RL] * x_hat[i] -
                          (x_hat[SIG_V_HIGH] + theta_sys[i][IDX_VD]) * (1.0f - duty_bot[i])) /
                         L[i];
        x_dot_model[PHASES_COUNT] += x_hat[i] * (1.0f - duty_bot[i]);
    }
    x_dot_model[PHASES_COUNT] -= x_hat[SIG_I_HIGH] / C;
#elif PWM_MODE == PWM_MODE_BUCK
    (void)duty_bot;

    for (int i = 0; i < PHASES_COUNT; i++)
    {
        x_dot_model[i] = ((x_hat[SIG_V_HIGH] + theta_sys[i][IDX_VD]) * duty_top[i] -
                          theta_sys[i][IDX_RL] * x_hat[i] -
                          (x_hat[SIG_V_LOW] + theta_sys[i][IDX_VD])) /
                         L[i];
        x_dot_model[PHASES_COUNT] += x_hat[i];
    }
    x_dot_model[PHASES_COUNT] -= x_hat[SIG_I_LOW] / C;

#elif PWM_MODE == PWM_MODE_COMPLEMENTARY
    (void)duty_bot;

    // Synchronous bridge: VD neglected, the switch node voltage is V_HIGH * duty_top
    for (int i = 0; i < PHASES_COUNT; i++)
    {
        x_dot_model[i] = (x_hat[SIG_V_LOW] - theta_sys[i][IDX_RL] * x_hat[i] -
                          x_hat[SIG_V_HIGH] * duty_top[i]) /
                         L[i];
        x_dot_model[PHASES_COUNT] += x_hat[i] * duty_top[i];
    }
    x_dot_model[PHASES_COUNT] -= x_hat[SIG_I_HIGH] / C;
#endif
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