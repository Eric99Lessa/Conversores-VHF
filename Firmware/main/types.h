#pragma once

#include <stdint.h>
#include "config.h"
#include "freertos/FreeRTOS.h"
#include "driver/adc.h"

typedef enum
{
    CTRL_OPEN = 0,
    CTRL_CASCADE,
    CTRL_FBLIN,
    CTRL_IDA_PBC
} control_mode_t;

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

typedef struct
{
    portMUX_TYPE telem_mux;
    volatile uint8_t pwm_mode;  // e.g. PWM_MODE_BOOST
    volatile uint8_t ctrl_mode; // updated by SPI task at runtime
    volatile float z[Z_COUNT];
    volatile float x[SIG_COUNT];
    volatile float x_pred[SIG_COUNT];
    volatile float x_dot[SIG_COUNT];
    volatile float x_dot_model[PHASES_COUNT + 1];
    volatile float theta_sys[PHASES_COUNT][PARAMS_SYS_COUNT];
    volatile float theta_load[PARAMS_LOAD_COUNT];
    volatile float d_bot[PHASES_COUNT];
    volatile float d_top[PHASES_COUNT];
    volatile float Vout_ref;
    volatile float IL_ref;
    volatile float d_cmd[PHASES_COUNT];
} task_params_t;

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