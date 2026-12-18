#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/adc.h"
#include "driver/mcpwm.h"
#include "control_config.h" // modes, PWM frequency, duty limits, control rate

// CHOOSE ESP
#define COMMS_MODE_OFF 0 // CONTROL ESP
#define COMMS_MODE_ON 1  // COMMS ESP
#define COMMS_MODE COMMS_MODE_OFF

// BLUETOOTH (communication ESP32, bluetooth.c): SPP server name and the fixed pairing PIN (4-16 digits; set your own)
#define BT_DEVICE_NAME "Conversores"
#define BT_PIN "1234"

// PWM
#define PWM_INIT_DUTY_PC 0.0f
#define PWM_UNIT MCPWM_UNIT_0
// Dead time in units of 100 ns (the dead-time resolution is 100 ns with the default clock).
#define PWM_DEADTIME_RED 20 // 20 * 100 ns = 2 us (same as the simulation, p.t_dead)
#define PWM_DEADTIME_FED 20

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
