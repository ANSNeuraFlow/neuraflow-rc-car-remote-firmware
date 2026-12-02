#pragma once

#include <stdbool.h>

#include "control_mux.h"

control_channel_t *channel_wifi_get(void);
bool channel_wifi_steer_test(void);
bool channel_wifi_steer_hold(float *steering);
