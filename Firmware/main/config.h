#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/adc.h"
#include "driver/mcpwm.h"

// CHOOSE ESP
#define COMMS_MODE_OFF 0 // CONTROL ESP
#define COMMS_MODE_ON 1  // COMMS ESP
#define COMMS_MODE COMMS_MODE_OFF

// CHOOSE OPERATION MODE
#define OP_MODE_STANDALONE 0 // Converter working alone
#define OP_MODE_INTEGRATED 1 // Converter on a larger system
#define OPERATION_MODE OP_MODE_STANDALONE

// CHOOSE PWM MODE
#define PWM_MODE_BOOST 0
#define PWM_MODE_BUCK 1
#define PWM_MODE_COMPLEMENTARY 2
#define PWM_MODE PWM_MODE_BOOST

// CHOOSE IF THERE IS A SENSOR FOR IL_OUT
#define IL_OUT_NO_SENSOR 0
#define IL_OUT_WITH_SENSOR 1
#define IL_OUT_MEAS IL_OUT_NO_SENSOR

// CHOOSE INTEGRATION APPROXIMATION METHOD
#define INT_METHOD_FORWARD 0
#define INT_METHOD_BACKWARD 1
#define INT_METHOD_TUSTIN 2
#define INT_METHOD INT_METHOD_TUSTIN

// CHOOSE IF THE PLANT MUST BE IDENTIFIED
#define PLANT_ID_OFF 0
#define PLANT_ID_ON 1
#define PLANT_ID PLANT_ID_OFF

// CHOOSE IF THE LOAD MUST BE IDENTIFIED
#define LOAD_ID_OFF 0
#define LOAD_ID_ON 1
#define LOAD_ID LOAD_ID_OFF

// PWM
#define PWM_FREQUENCY_HZ 20000
#define PWM_INIT_DUTY_PC 0.0f
#define PWM_UNIT MCPWM_UNIT_0
// Dead time in units of 100 ns (the dead-time resolution is 100 ns with the default clock).
#define PWM_DEADTIME_RED 20 // 20 * 100 ns = 2 us (same as the simulation, p.t_dead)
#define PWM_DEADTIME_FED 20
#define PHASES_COUNT 3
#define DUTY_MIN 0.0f
#define DUTY_MAX 0.7f

// GPÌO
#define U_L_GPIO (22)
#define V_L_GPIO (21)
#define W_L_GPIO (5)
#define U_U_GPIO (23)
#define V_U_GPIO (3)
#define W_U_GPIO (18)
#define U_ERR_GPIO (1)
#define V_ERR_GPIO (19)
#define W_ERR_GPIO (17)

// CONTROL PERIOD
#define CONTROL_RATE_HZ 1000
#define CONTROL_PERIOD_TICKS pdMS_TO_TICKS(1000 / CONTROL_RATE_HZ)

// ADC
#define ADC_SAMPLES_PER_CH 4 // Number of samples to average for each channel
#define ADC_WIDTH_CFG ADC_WIDTH_BIT_12
#define ADC_ATTEN_CFG ADC_ATTEN_DB_11

// SPI pins/host
#define PIN_MISO 12
#define PIN_MOSI 13
#define PIN_SCK 14
#define PIN_CS 27

// TASK CORES / PRIORITIES
#define CORE_MAIN 0
#define CORE_SCND 1
#define PRIO_LOW 0
#define PRIO_HIGH 1
