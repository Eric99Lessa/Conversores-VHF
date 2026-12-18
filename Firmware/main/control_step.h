#pragma once

// Control core: one control period (measurements -> duties), without hardware. control.c (control_task) wraps it
// with the ADC, the MCPWM and the telemetry; the simulation runs the same code as a MEX
// (Matlab/converter_control/controller/firmware, simulate_converter ControllerCode="Firmware").

#include "control_types.h"

// Parameters of the laws and estimators. control_params_default: the firmware's values (calibration.h and the
// gains below); the simulation fills them from its controller settings.
typedef struct
{
    float Ts;                      // control period [s] (1 / CONTROL_RATE_HZ)
    float L[PHASES_COUNT];         // inductances [H]
    float C;                       // capacitance of the load side [F]
    float RL0, VD0;                // initial plant parameters (theta_sys; identified when plant_id)
    float VI, R_igbt, R_diode;     // known device drops: IGBT threshold, IGBT / diode resistance (model.h leg_drops)
    float Kp_i, Ti_i;              // fixed gains of the current law, for the simulation's studies; Kp_i = 0 (the
                                   // firmware): computed when the control mode changes (gains.c)
    float Kp_V, Ti_V;              // VOLTAGE_CTRL_PI_EQ: IL_ref = IL_eq + Kp_V (err_V + int / Ti_V)
    float R_meas[SIG_COUNT];       // OBS_KF: measurement noise (variance)
    float Q_val[SIG_COUNT];        //         process noise of the value (variance per period)
    float Q_dot[SIG_COUNT];        //         process noise of the derivative
    float mkf_r[SIG_COUNT];        // OBS_MODEL_KF: measurement noise (std; I_HIGH only with its sensor)
    float mkf_q[SIG_COUNT];        //               process noise (std per period; the last one: the load current)
    bool plant_id;                 // run the identifications (only where PLANT_ID / LOAD_ID compile them in)
    bool load_id;
} control_params_t;

// References and commands of one period (task_params_t on the ESP32, written by the SPI commands)
typedef struct
{
    uint8_t ctrl_mode;             // control_mode_t (M command)
    uint8_t observer;              // observer_type_t (O command)
    float Vout_ref;                // voltage loop reference (V command)
    float IL_ref;                  // current reference (I command)
    float d_cmd[PHASES_COUNT];     // open-loop duty (D command): low IGBT, Buck: high IGBT
} control_refs_t;

// State kept between periods (the former locals of control_task)
typedef struct
{
    float theta_sys[PHASES_COUNT][PARAMS_SYS_COUNT];
    float theta_load[PARAMS_LOAD_COUNT];
    plant_id_state_t plant_id_state;
    load_id_state_t load_id_state;
    observer_state_t obs;
    float x_hat[SIG_COUNT], x_dot_hat[SIG_COUNT];
    float x_dot_model[PHASES_COUNT + 1];
    float duty_bot[PHASES_COUNT], duty_top[PHASES_COUNT]; // output of the last step (to the PWM)
    uint8_t ctrl_mode;             // control_mode_t of the last step
    float Kp_i, Ti_i;              // its gains: CTRL_CASCADE duty, CTRL_FBLIN imposed IL' = Kp_i (err + int / Ti_i)
    bool gains_ok;                 // false: no valid gains (gains.c), the duty stays at 0
    float err_I[PHASES_COUNT], err_I_ant[PHASES_COUNT], int_err_I[PHASES_COUNT];
    float err_V_ant, int_err_V;
    float IL_ref;                  // reference used by the last step
    bool started;                  // false until the first step is done
} control_state_t;

void control_params_default(control_params_t *p);
void control_init(control_state_t *s, const control_params_t *p);

// One period. z_meas: the Z_COUNT measurements (adc_signal_t order; currents in the control direction).
// Leaves the duties in s->duty_bot / s->duty_top and fills the telemetry values it owns in tv (all but t_exec_us,
// t_period_us, duty (read back from the MCPWM) and adc_raw).
void control_step(control_state_t *s, const control_params_t *p, const control_refs_t *r,
                  const float z_meas[Z_COUNT], telem_values_t *tv);
