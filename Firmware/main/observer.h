#pragma once

#include "control_types.h"

void kf_update_states(const float x_pred[], const float x_dot_pred[], float p11[], float p12[], float p22[],
                      const float z[], const float R[], float x_val[], float x_dot[], const int count);
void kf_predict_states(float x_pred[], float x_dot_pred[], const float x_val[], const float x_dot[],
                       float p11[], float p12[], float p22[], const float q_val[], const float q_dot[], const float Ts, const int count);

#if PLANT_ID == PLANT_ID_ON
// MRAC-based (Adam) update for RL and VD
void plant_id_update(plant_id_state_t *state,
                     float theta_sys[PHASES_COUNT][PARAMS_SYS_COUNT],
                     const float x_hat[],
                     const float x_dot_hat[],
                     const float duty_bot[],
                     const float duty_top[],
                     const float L[],
                     float VI, float R_igbt, float R_diode);
#endif

#if LOAD_ID == LOAD_ID_ON
// Adam update for load conductance and DC current
void load_id_update(load_id_state_t *state,
                    float theta_load[PARAMS_LOAD_COUNT],
                    const float x_hat[],
                    const float x_dot_hat[],
                    const float C);
#endif