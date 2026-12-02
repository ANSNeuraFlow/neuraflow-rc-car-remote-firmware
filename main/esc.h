#pragma once

#include <stdbool.h>

#include "esp_err.h"

esp_err_t esc_init(void);
void esc_set_throttle(float throttle);
bool esc_is_armed(void);
int esc_get_pulse_us(void);
