#pragma once

#include <stdint.h>
#include "config.h"
#include "control_types.h" // enums, telem_values_t, identification states
#include "freertos/FreeRTOS.h"
#include "driver/adc.h"

typedef struct
{
    uint16_t seq; // control period counter (wraps)
    telem_values_t v;
} telem_snapshot_t;

typedef struct
{
    portMUX_TYPE telem_mux;
    volatile uint8_t pwm_mode;  // e.g. PWM_MODE_BOOST
    volatile uint8_t ctrl_mode; // updated by SPI task at runtime
    telem_snapshot_t telem;       // last control period's values (under telem_mux)
    volatile uint16_t telem_mask; // telemetry groups sent (CMD_TELEM_MASK)
    volatile float Vout_ref;
    volatile float IL_ref;
    volatile float d_cmd[PHASES_COUNT];
} task_params_t;
