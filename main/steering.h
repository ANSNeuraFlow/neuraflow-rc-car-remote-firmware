#pragma once

#include <stdbool.h>

#include "esp_err.h"

typedef struct {
    int pulse_us;
    int left;
    int center;
    int right;
    bool calibrated;
    bool invert;
    bool calibrating;
} steering_status_t;

esp_err_t steering_init(void);
void steering_set_target(float steering);
void steering_get_status(steering_status_t *status);
esp_err_t steering_capture(const char *point);
esp_err_t steering_save(void);
esp_err_t steering_set_invert(bool invert);
void steering_set_calibrating(bool on);
bool steering_is_calibrating(void);
esp_err_t steering_set_calib_pulse(int pulse_us);
