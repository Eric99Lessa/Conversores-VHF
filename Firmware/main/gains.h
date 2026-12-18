#pragma once

#include "control_step.h" // control_params_t

// Gains of the current laws, computed once, when the control mode changes (control_step.c): they depend on the
// converter (PWM_MODE), the law and the source voltage. Design values: calibration.h. A new law: its function in
// gains.c and a case in current_gains.
//   duty or imposed IL' = Kp (err + int err / Ti)
// V_source: the source side's voltage (V_LOW; Buck: V_HIGH). false: no valid gains (Kp, Ti left at 0)
bool current_gains(control_mode_t mode, const control_params_t *p, float V_source, float *Kp, float *Ti);
