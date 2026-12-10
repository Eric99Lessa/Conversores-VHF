#pragma once

// Control settings without hardware dependencies: included by config.h (firmware) and by the control core
// (control_step.c, model.c, observer.c, optim.c), which also builds as a MATLAB MEX for the simulation
// (Matlab/converter_control/controller/firmware). The selections are #ifndef so that build can set them (-D).

// CHOOSE OPERATION MODE
#define OP_MODE_STANDALONE 0 // Converter working alone
#define OP_MODE_INTEGRATED 1 // Converter on a larger system
#ifndef OPERATION_MODE
#define OPERATION_MODE OP_MODE_STANDALONE
#endif

// CHOOSE THE VOLTAGE CONTROL (outer loop, gives IL_ref to the current control; standalone only)
#define VOLTAGE_CTRL_OFF 0   // no voltage loop: IL_ref from the I command (or the larger system when integrated)
#define VOLTAGE_CTRL_PI_EQ 1 // IL_ref = IL_eq(Vout_ref) + PI of the voltage error (gains: control.c, not designed yet)
#ifndef VOLTAGE_CTRL
#define VOLTAGE_CTRL VOLTAGE_CTRL_OFF
#endif

// CHOOSE PWM MODE
#define PWM_MODE_BOOST 0
#define PWM_MODE_BUCK 1
#define PWM_MODE_COMPLEMENTARY 2
#ifndef PWM_MODE
#define PWM_MODE PWM_MODE_BOOST
#endif

// CHOOSE IF THERE IS A SENSOR FOR IL_OUT
#define IL_OUT_NO_SENSOR 0
#define IL_OUT_WITH_SENSOR 1
#ifndef IL_OUT_MEAS
#define IL_OUT_MEAS IL_OUT_NO_SENSOR
#endif

// CHOOSE INTEGRATION APPROXIMATION METHOD
#define INT_METHOD_FORWARD 0
#define INT_METHOD_BACKWARD 1
#define INT_METHOD_TUSTIN 2
#ifndef INT_METHOD
#define INT_METHOD INT_METHOD_TUSTIN
#endif

// CHOOSE IF THE PLANT MUST BE IDENTIFIED
#define PLANT_ID_OFF 0
#define PLANT_ID_ON 1
#ifndef PLANT_ID
#define PLANT_ID PLANT_ID_OFF
#endif

// CHOOSE IF THE LOAD MUST BE IDENTIFIED
#define LOAD_ID_OFF 0
#define LOAD_ID_ON 1
#ifndef LOAD_ID
#define LOAD_ID LOAD_ID_OFF
#endif

// PWM (values the control core needs; the MCPWM setup is in config.h / pwm.c)
#define PWM_FREQUENCY_HZ 20000
// MCPWM timer clock of the legacy driver (IDF 4.4 default, pwm.c keeps it): 160 MHz / 16 / 10 = 1 MHz.
// Period = PWM_PERIOD_TICKS ticks; the applied duty is a whole number of ticks (task_plan.md #37).
#define PWM_TIMER_RES_HZ 1000000
#define PWM_PERIOD_TICKS (PWM_TIMER_RES_HZ / PWM_FREQUENCY_HZ)
#define PHASES_COUNT 3
#define DUTY_MIN 0.0f
#define DUTY_MAX 0.9f

// CONTROL PERIOD
#ifndef CONTROL_RATE_HZ
#define CONTROL_RATE_HZ 1000
#endif
