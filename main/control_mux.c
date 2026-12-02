#include "control_mux.h"

#include <stdio.h>
#include <string.h>

#include "board.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

/*
 * Arbitrates between control channels (web app now, PC/FFB link later).
 * A channel counts only while its last command is younger than
 * BOARD_LINK_TIMEOUT_MS; among those the highest priority wins, unless one
 * channel is pinned. With no fresh channel the output is neutral: that is the
 * link-loss failsafe for both throttle and steering.
 */

#define CONTROL_MUX_MAX 4

typedef struct {
    control_channel_t *channel;
    control_command_t command;
    int64_t last_us;
    bool used;
    bool enabled;
} control_slot_t;

static control_slot_t s_slots[CONTROL_MUX_MAX];
static SemaphoreHandle_t s_lock;
static char s_pinned[16];
static bool s_has_pin;

static float clampf(float value)
{
    if (value > 1.0f) {
        return 1.0f;
    }
    if (value < -1.0f) {
        return -1.0f;
    }
    return value;
}

static control_slot_t *find_slot(const control_channel_t *channel)
{
    for (int i = 0; i < CONTROL_MUX_MAX; i++) {
        if (s_slots[i].used && s_slots[i].channel == channel) {
            return &s_slots[i];
        }
    }
    return NULL;
}

static control_slot_t *find_slot_by_name(const char *name)
{
    if (name == NULL) {
        return NULL;
    }
    for (int i = 0; i < CONTROL_MUX_MAX; i++) {
        if (s_slots[i].used && strcmp(s_slots[i].channel->name, name) == 0) {
            return &s_slots[i];
        }
    }
    return NULL;
}

esp_err_t control_mux_init(void)
{
    if (s_lock != NULL) {
        return ESP_OK;
    }
    s_lock = xSemaphoreCreateMutex();
    if (s_lock == NULL) {
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

esp_err_t control_mux_register(control_channel_t *channel)
{
    if (channel == NULL || channel->name == NULL || channel->name[0] == '\0') {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_lock == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t result = ESP_ERR_NO_MEM;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (find_slot(channel) != NULL || find_slot_by_name(channel->name) != NULL) {
        result = ESP_ERR_INVALID_STATE;
    } else {
        for (int i = 0; i < CONTROL_MUX_MAX; i++) {
            if (!s_slots[i].used) {
                s_slots[i] = (control_slot_t){
                    .channel = channel,
                    .used = true,
                    .enabled = true,
                };
                result = ESP_OK;
                break;
            }
        }
    }
    xSemaphoreGive(s_lock);
    return result;
}

void control_mux_submit(control_channel_t *channel, const control_command_t *command)
{
    if (channel == NULL || command == NULL || s_lock == NULL) {
        return;
    }
    /* NaN fails both comparisons in clampf, so reject it here. */
    if (command->throttle != command->throttle || command->steering != command->steering) {
        return;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    control_slot_t *slot = find_slot(channel);
    if (slot != NULL) {
        slot->command.throttle = clampf(command->throttle);
        slot->command.steering = clampf(command->steering);
        slot->last_us = esp_timer_get_time();
    }
    xSemaphoreGive(s_lock);
}

esp_err_t control_mux_set_enabled(const char *name, bool enabled)
{
    if (s_lock == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t result = ESP_ERR_NOT_FOUND;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    control_slot_t *slot = find_slot_by_name(name);
    if (slot != NULL) {
        slot->enabled = enabled;
        result = ESP_OK;
    }
    xSemaphoreGive(s_lock);
    return result;
}

esp_err_t control_mux_pin(const char *name)
{
    if (s_lock == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t result = ESP_OK;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (name == NULL || name[0] == '\0') {
        s_has_pin = false;
    } else if (find_slot_by_name(name) == NULL || strlen(name) >= sizeof(s_pinned)) {
        result = ESP_ERR_NOT_FOUND;
    } else {
        snprintf(s_pinned, sizeof(s_pinned), "%s", name);
        s_has_pin = true;
    }
    xSemaphoreGive(s_lock);
    return result;
}

bool control_mux_get(control_command_t *out)
{
    control_command_t result = {0};
    bool fresh = false;

    if (s_lock != NULL) {
        int64_t now = esp_timer_get_time();
        int64_t timeout_us = (int64_t)BOARD_LINK_TIMEOUT_MS * 1000;
        const control_slot_t *best = NULL;

        xSemaphoreTake(s_lock, portMAX_DELAY);
        for (int i = 0; i < CONTROL_MUX_MAX; i++) {
            const control_slot_t *slot = &s_slots[i];
            if (!slot->used || !slot->enabled || slot->last_us == 0 ||
                now - slot->last_us > timeout_us) {
                continue;
            }
            if (s_has_pin && strcmp(slot->channel->name, s_pinned) != 0) {
                continue;
            }
            if (best == NULL || slot->channel->priority > best->channel->priority) {
                best = slot;
            }
        }
        if (best != NULL) {
            result = best->command;
            fresh = true;
        }
        xSemaphoreGive(s_lock);
    }

    if (out != NULL) {
        *out = result;
    }
    return fresh;
}
