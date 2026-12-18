#pragma once

// Types of the control core without hardware dependencies (see control_config.h); types.h adds the task ones.
#include <stdint.h>
#include <stdbool.h>
#include "control_config.h"

typedef enum
{
    CTRL_OPEN = 0,
    CTRL_CASCADE,
    CTRL_FBLIN,
    CTRL_IDA_PBC
} control_mode_t;

// Observer (observer.c): what turns the measurements z into x_hat and x_dot_hat, for the laws and the identifications
typedef enum
{
    OBS_NONE = 0, // the measurements, derivatives by backward difference
    OBS_KF,       // model-free Kalman filter: one per signal, value + derivative (constant derivative)
    OBS_MODEL_KF  // model-based Kalman filter: one for [IL, V_LOW, V_HIGH, I_load] on the averaged converter model
} observer_type_t;

typedef enum
{
    SIG_IL1 = 0,
    SIG_IL2,
    SIG_IL3,
    SIG_V_LOW,
    SIG_V_HIGH,
    SIG_I_HIGH,
    SIG_COUNT
} adc_signal_t;

typedef enum
{
    IDX_RL = 0,
    IDX_VD,
    PARAMS_SYS_COUNT
} params_sys_idx_t;

typedef enum
{
    IDX_G = 0,
    IDX_IDC,
    PARAMS_LOAD_COUNT
} params_load_idx_t;

typedef enum
{
    IDX_P_LOW,
    IDX_P_HIGH,
    IDX_P_R,
    IDX_P_D,
    IDX_P_L,
    IDX_P_C,
    P_COUNT
} power_idx_t;

#define Z_COUNT (SIG_COUNT - 1 + IL_OUT_MEAS)

// Telemetry values of one control period, in frame order: one block per group (communication.c telem_groups,
// same order). Every value is a float here; the frame encodes each as the type and scale of its column.
typedef struct
{
    float state;       // G0: PWM mode (bits 0-1) | control mode (bits 2-5) | observer (bits 6-9)
    float t_exec_us;   //     control_task execution time
    float t_period_us; //     time since the previous period's start
    float z[SIG_COUNT];  // G1: measurements (+ the I_HIGH pseudo-measurement without its sensor)
    float x[SIG_COUNT];  // G2: the observer's estimates
    float IL_ref;        // G3: inductor current reference used (I command or voltage loop; none in open loop)
    float duty[2 * PHASES_COUNT];       // G4: applied duty read back from the MCPWM (sent as ticks): bottom U V W, top U V W
    float duty_ctrl[2 * PHASES_COUNT];  // G5: controller duty before the quantization: bottom U V W, top U V W
    float d_cmd[PHASES_COUNT];          // G6: open-loop duty command
    float x_pred[SIG_COUNT];            // G7
    float x_dot[SIG_COUNT];             // G8
    float x_dot_model[PHASES_COUNT + 1];               // G9
    float theta_sys[PHASES_COUNT][PARAMS_SYS_COUNT];   // G10
    float theta_load[PARAMS_LOAD_COUNT];               // G11
    float err_I[PHASES_COUNT];                         // G12
    float int_err_I[PHASES_COUNT];
    float adc_raw[Z_COUNT];                            // G13: ADC counts (mean of ADC_SAMPLES_PER_CH)
    float p11[SIG_COUNT];                              // G14: KF covariances (OBS_MODEL_KF: p11 = its diagonal)
    float p12[SIG_COUNT];
    float p22[SIG_COUNT];
    float Kp_i, Ki_i;                                  // G15: gains of the current law (gains.c), 0 in open loop
} telem_values_t;

// Observer state
typedef struct
{
    uint8_t type;                                          // observer_type_t running
    float x_pred[SIG_COUNT], x_dot_pred[SIG_COUNT];        // prediction for the next period
    float p11[SIG_COUNT], p12[SIG_COUNT], p22[SIG_COUNT];  // OBS_KF: covariance of [value, derivative] per signal
    float P[SIG_COUNT][SIG_COUNT];                         // OBS_MODEL_KF: covariance, states in adc_signal_t order,
    float I_load;                                          //   the last one the load current (I_HIGH; Buck: on LV)
} observer_state_t;

// Adam state for plant (RL, VD) identification
typedef struct
{
    float m[PHASES_COUNT][PARAMS_SYS_COUNT];
    float v[PHASES_COUNT][PARAMS_SYS_COUNT];
    int step;
} plant_id_state_t;

// Adam state for load identification
typedef struct
{
    float m[PARAMS_LOAD_COUNT];
    float v[PARAMS_LOAD_COUNT];
    int step;
} load_id_state_t;
