#pragma once

#include <stdbool.h>

#include "esp_err.h"

typedef enum {
    LIGHTS_OFF = 0,
    LIGHTS_SOLID,
    LIGHTS_BLINK,
} lights_mode_t;

typedef struct {
    lights_mode_t mode;
    int brightness; /* 0..100 % */
    float hz;       /* blink frequency */
} lights_status_t;

esp_err_t lights_init(void);
void lights_update(void);
void lights_set(const lights_status_t *settings);
void lights_get(lights_status_t *out);
const char *lights_mode_name(lights_mode_t mode);
bool lights_mode_parse(const char *name, lights_mode_t *out);
