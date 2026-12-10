#pragma once

#include "esp_err.h"
#include "types.h"

esp_err_t pwm_setup(void);
void pwm_update_duty(const float duty_bot[PHASES_COUNT], const float duty_top[PHASES_COUNT]);
void pwm_get_duty_applied(float duty_bot[PHASES_COUNT], float duty_top[PHASES_COUNT]);