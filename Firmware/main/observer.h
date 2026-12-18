#pragma once

#include "control_step.h" // control_state_t, control_params_t

// The observer selected by the O command (observer_type_t). A new one: a value in observer_type_t, its functions in
// observer.c, a case in each of these three, its name in console.c.
// observer_start: (re)starts the state at the measurements, in the first period and when the selection changes
// observer_update: s->x_hat, s->x_dot_hat from the measurements z; start: observer_start was just called
// observer_predict: the prediction for the next period (s->obs.x_pred), after the laws set the duty
void observer_start(control_state_t *s, const control_params_t *p, observer_type_t type, const float z[SIG_COUNT]);
void observer_update(control_state_t *s, const control_params_t *p, const float z[SIG_COUNT], bool start);
void observer_predict(control_state_t *s, const control_params_t *p);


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