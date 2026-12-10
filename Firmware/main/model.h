#pragma once

#include "control_types.h"

float model_estimate_i_high(const float x_hat[], const float duty_bot[], const float duty_top[], const float x_dot_vout, const float C);
void model_derivatives(float x_dot_model[], const float x_hat[], const float duty_bot[], const float duty_top[],
                       const float L[], const float theta_sys[][PARAMS_SYS_COUNT],
                       const float C, const float I_load);
float model_load_current(const float x_hat[], const float x_dot_hat[], const float C);
void model_power(float P[], const float x_hat[], const float x_dot_model[],
                 const float duty_bot[], const float duty_top[], const float L[], const float theta_sys[][PARAMS_SYS_COUNT],
                 const float C);
float model_IL_eq(const float theta_sys[][2], const float I_load_eq,
                  const float V_LOW, const float I_HIGH, const float V_HIGH_ref);