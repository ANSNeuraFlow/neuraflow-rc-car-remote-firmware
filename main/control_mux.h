#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

typedef struct {
    float throttle;
    float steering;
} control_command_t;

typedef struct control_channel control_channel_t;

struct control_channel {
    const char *name;
    uint8_t priority;
    void *ctx;
    esp_err_t (*start)(control_channel_t *self);
    esp_err_t (*stop)(control_channel_t *self);
};

esp_err_t control_mux_init(void);
esp_err_t control_mux_register(control_channel_t *channel);
void control_mux_submit(control_channel_t *channel, const control_command_t *command);
esp_err_t control_mux_set_enabled(const char *name, bool enabled);
esp_err_t control_mux_pin(const char *name);
bool control_mux_get(control_command_t *out);
