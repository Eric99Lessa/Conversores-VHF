#pragma once

#include "esp_err.h"

esp_err_t adc_setup(void);
void adc_read_states(float z[], float raw[], int count);