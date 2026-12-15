#pragma once

#include "control_types.h"

// Parameters
#define C_nom 0.012f
#define L_nom 0.08f
#define RL_nom 0.001f
#define VD_nom 0.8f
// Devices (SKiM450GD126D datasheet, 25 degC typ.; the simulation's igbt.sldd / diode.sldd): known to the model,
// not identified (#73)
#define VI_nom 1.0f          // IGBT threshold V_CE0 [V]
#define R_IGBT_nom 2.5e-3f   // IGBT on-resistance (chip + terminals) [Ohm]
#define R_DIODE_nom 3.9e-3f  // diode on-resistance [Ohm]

// Minimum and maximum values
#define RL_MIN 0.001f
#define RL_MAX 1.0f
#define VD_MIN 0.7f
#define VD_MAX 2.0f

// Minimum and maximum values for load id
#define G_LOAD_MAX 2.0f
#define IDC_LOAD_MAX 150.0f

// threshold in ADC reading to measurement conversion
#define ADC_THR 2890

#define ADC_LIN_COEFF1 {               \
    [SIG_IL1] = 0.016355301309278f,    \
    [SIG_IL2] = 0.016355301309278f,    \
    [SIG_IL3] = 0.016355301309278f,    \
    [SIG_V_HIGH] = 0.046537663880674f, \
    [SIG_V_LOW] = 0.031158767346203f,  \
    [SIG_I_HIGH] = 0.016355301309278f, \
}

#define ADC_IND_COEFF1 {               \
    [SIG_IL1] = 3.080442675490790f,    \
    [SIG_IL2] = 3.080442675490790f,    \
    [SIG_IL3] = 3.080442675490790f,    \
    [SIG_V_HIGH] = 6.700344761853321f, \
    [SIG_V_LOW] = 5.047952876931346f,  \
    [SIG_I_HIGH] = 3.080442675490790f, \
}

#define ADC_LIN_COEFF2 {               \
    [SIG_IL1] = 0.012291085427038f,    \
    [SIG_IL2] = 0.012291085427038f,    \
    [SIG_IL3] = 0.012291085427038f,    \
    [SIG_V_HIGH] = 0.046537663880674f, \
    [SIG_V_LOW] = 0.020762618848175f,  \
    [SIG_I_HIGH] = 0.012291085427038f, \
}

#define ADC_IND_COEFF2 {                \
    [SIG_IL1] = 14.826026575166821f,    \
    [SIG_IL2] = 14.826026575166821f,    \
    [SIG_IL3] = 14.826026575166821f,    \
    [SIG_V_HIGH] = 6.700344761853321f,  \
    [SIG_V_LOW] = 35.092822036233684f,  \
    [SIG_I_HIGH] = 14.826026575166821f, \
}

#define R_MEAS {          \
    [SIG_IL1] = 0.01f,    \
    [SIG_IL2] = 0.01f,    \
    [SIG_IL3] = 0.01f,    \
    [SIG_V_HIGH] = 0.01f, \
    [SIG_V_LOW] = 0.01f,  \
    [SIG_I_HIGH] = 0.01f, \
}

#define Q_VAL {             \
    [SIG_IL1] = 0.0001f,    \
    [SIG_IL2] = 0.0001f,    \
    [SIG_IL3] = 0.0001f,    \
    [SIG_V_HIGH] = 0.0001f, \
    [SIG_V_LOW] = 0.0001f,  \
    [SIG_I_HIGH] = 0.0001f, \
}

#define Q_DOT {          \
    [SIG_IL1] = 1.0f,    \
    [SIG_IL2] = 1.0f,    \
    [SIG_IL3] = 1.0f,    \
    [SIG_V_HIGH] = 1.0f, \
    [SIG_V_LOW] = 1.0f,  \
    [SIG_I_HIGH] = 1.0f, \
}
