#pragma once

#include "control_types.h"

// Drops of the conducting devices in the leg equation, IL in the control direction, a = fraction of the period the
// switch node is on HV (the simulation's device_drops, control_task.m; #73, 2026-12-15):
//   L IL' = s (V_LV - a V_HV) - RL IL - ((1 - a)(v0 + r0 IL) + a (v1 + r1 IL)),  s = -1 in Buck, +1 otherwise.
// Load on HV (Boost, complementary): high diode while on HV (VD, R_diode), low IGBT while on 0 (VI, R_igbt);
// load on LV (Buck): high IGBT while on HV, low diode while on 0. VD from theta_sys (identified), the rest known.
static inline void leg_drops(float VD, float VI, float R_igbt, float R_diode, float *v0, float *r0, float *v1, float *r1)
{
#if PWM_MODE == PWM_MODE_BUCK
    *v1 = VI;  *r1 = R_igbt;
    *v0 = VD;  *r0 = R_diode;
#else
    *v1 = VD;  *r1 = R_diode;
    *v0 = VI;  *r0 = R_igbt;
#endif
}

// Fraction of the period each switch node is on HV, a
static inline float hv_fraction(const float duty_bot[], const float duty_top[], int i)
{
#if PWM_MODE == PWM_MODE_BOOST
    (void)duty_top;
    return 1.0f - duty_bot[i];
#else
    (void)duty_bot;
    return duty_top[i];
#endif
}

// Fraction of the phase's current (control direction) that reaches the load's side: a on HV, all of it on LV (Buck)
static inline float load_fraction(const float duty_bot[], const float duty_top[], int i)
{
#if PWM_MODE == PWM_MODE_BUCK
    (void)duty_bot;
    (void)duty_top;
    (void)i;
    return 1.0f;
#else
    return hv_fraction(duty_bot, duty_top, i);
#endif
}

// The averaged model as one matrix, M = [A b; 0 0] with x' = A x + b (model_derivatives' equations), states
// [IL1..3, V_LOW, V_HIGH, I_load]; the source's voltage and the load current constant (random walks in the observer)
void model_matrix(float M[SIG_COUNT + 1][SIG_COUNT + 1], const float duty_bot[], const float duty_top[], const float L[],
                  const float theta_sys[][PARAMS_SYS_COUNT], float C, float VI, float R_igbt, float R_diode);
float model_estimate_i_high(const float x_hat[], const float duty_bot[], const float duty_top[], const float x_dot_vout, const float C);
void model_derivatives(float x_dot_model[], const float x_hat[], const float duty_bot[], const float duty_top[],
                       const float L[], const float theta_sys[][PARAMS_SYS_COUNT],
                       const float C, const float I_load, float VI, float R_igbt, float R_diode);
float model_load_current(const float x_hat[], const float x_dot_hat[], const float C);
void model_power(float P[], const float x_hat[], const float x_dot_model[],
                 const float duty_bot[], const float duty_top[], const float L[], const float theta_sys[][PARAMS_SYS_COUNT],
                 const float C);
float model_IL_eq(const float theta_sys[][2], const float I_load_eq,
                  const float V_LOW, const float I_HIGH, const float V_HIGH_ref);