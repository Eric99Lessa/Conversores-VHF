#pragma once

#include "control_types.h"

// Parameters
#define C_nom 0.012f
#define L_nom 80e-6f // IT 80-75 datasheet (+-10 %), as the simulation (inductor_IT80_75.sldd); was 0.08f until 2026-12-18 (#105)
#define RL_nom 0.1f // the simulation's (p.R_L, p.VD: the gains were designed with them); 0.001 and 0.8 until 2026-12-18 (#105)
#define VD_nom 1.1f // diode V_F0, SKiM450GD126D datasheet
// Devices (SKiM450GD126D datasheet, 25 degC typ.; the simulation's igbt.sldd / diode.sldd): known to the model,
// not identified (#73)
#define VI_nom 1.0f          // IGBT threshold V_CE0 [V]
#define R_IGBT_nom 2.5e-3f   // IGBT on-resistance (chip + terminals) [Ohm]
#define R_DIODE_nom 3.9e-3f  // diode on-resistance [Ohm]

// Design of the current laws' gains (gains.c, computed when the control mode changes): the simulation's
// current_control_test design (2026-12-09)
#define PI_FC_HZ 180.0f      // PI: crossover [Hz]
#define PI_PHASE_DEG -60.0f  //     phase of the PI there [deg]
#define FBL_TS 0.03f         // feedback linearization: settling time [s]
#define FBL_ZETA 0.70710678f //     damping
#define IL_DESIGN 10.0f      // design current per phase [A]
#define R_LOAD_nom 1.0f      // load resistor [Ohm]: SET IT TO THE BENCH'S (not measurable at 0 A)
#define F_SENSOR_HZ 1000.0f  // cutoff of the sensors' RC filter [Hz] (the simulation's p.f_sensor)
#define V_SOURCE_MIN 5.0f    // below it [V] the source is taken as off: no PI gains, duty 0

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

// Model-free Kalman filter (OBS_KF), per signal: measurement noise, process noise of the value and of the derivative
// (variances per period). Q 100x the first values since 2026-12-18 (user, #102: at Q_VAL 1e-4, Q_DOT 1 the filter's lag
// made the Buck's current loop oscillate).
#define R_MEAS {          \
    [SIG_IL1] = 0.01f,    \
    [SIG_IL2] = 0.01f,    \
    [SIG_IL3] = 0.01f,    \
    [SIG_V_HIGH] = 0.01f, \
    [SIG_V_LOW] = 0.01f,  \
    [SIG_I_HIGH] = 0.01f, \
}

#define Q_VAL {           \
    [SIG_IL1] = 0.01f,    \
    [SIG_IL2] = 0.01f,    \
    [SIG_IL3] = 0.01f,    \
    [SIG_V_HIGH] = 0.01f, \
    [SIG_V_LOW] = 0.01f,  \
    [SIG_I_HIGH] = 0.01f, \
}

#define Q_DOT {            \
    [SIG_IL1] = 100.0f,    \
    [SIG_IL2] = 100.0f,    \
    [SIG_IL3] = 100.0f,    \
    [SIG_V_HIGH] = 100.0f, \
    [SIG_V_LOW] = 100.0f,  \
    [SIG_I_HIGH] = 100.0f, \
}

// Model-based Kalman filter (OBS_MODEL_KF), standard deviations. MKF_R: noise of the averaged reading (the simulation's
// 12 ADC counts / 4 readings, a placeholder until it is measured: #9). MKF_Q per control period, controller_settings'
// values: voltages 0.01 V on the load's side, 0.05 V on the source's (a source with sag or ripple; the simulation takes
// 0.0005 V for an ideal DC one); the last one is the load current (3 A/sqrt(s) at 1 kHz).
#define MKF_R {           \
    [SIG_IL1] = 0.1f,     \
    [SIG_IL2] = 0.1f,     \
    [SIG_IL3] = 0.1f,     \
    [SIG_V_HIGH] = 0.28f, \
    [SIG_V_LOW] = 0.19f,  \
    [SIG_I_HIGH] = 0.1f,  \
}

#define MKF_Q_V_LOAD 0.01f
#define MKF_Q_V_SOURCE 0.05f
#if PWM_MODE == PWM_MODE_BUCK
#define MKF_Q_V_LOW MKF_Q_V_LOAD
#define MKF_Q_V_HIGH MKF_Q_V_SOURCE
#else
#define MKF_Q_V_LOW MKF_Q_V_SOURCE
#define MKF_Q_V_HIGH MKF_Q_V_LOAD
#endif
#define MKF_Q {                   \
    [SIG_IL1] = 0.05f,            \
    [SIG_IL2] = 0.05f,            \
    [SIG_IL3] = 0.05f,            \
    [SIG_V_HIGH] = MKF_Q_V_HIGH,  \
    [SIG_V_LOW] = MKF_Q_V_LOW,    \
    [SIG_I_HIGH] = 0.095f,        \
}
