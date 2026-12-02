#include "lights.h"

#include <stdbool.h>
#include <string.h>

#include "board.h"
#include "driver/ledc.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"

/*
 * Lights on BOARD_LIGHTS_GPIO through a transistor (active high), dimmed with
 * PWM. Settings come from the web app; lights_update() runs in the control
 * loop and drives the blink phase.
 */

static const char *TAG = "lights";

static const ledc_mode_t LIGHTS_SPEED = LEDC_LOW_SPEED_MODE;
static const ledc_timer_t LIGHTS_TIMER = LEDC_TIMER_2;
static const ledc_channel_t LIGHTS_CHANNEL = LEDC_CHANNEL_2;
static const ledc_timer_bit_t LIGHTS_BITS = LEDC_TIMER_10_BIT;

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static lights_status_t s_settings = {
    .mode = LIGHTS_OFF,
    .brightness = 100,
    .hz = 2.0f,
};
static int64_t s_blink_start_us;
static bool s_ready;
static uint32_t s_duty;

static void output_duty(uint32_t duty)
{
    if (!s_ready || duty == s_duty) {
        return;
    }
    ledc_set_duty(LIGHTS_SPEED, LIGHTS_CHANNEL, duty);
    ledc_update_duty(LIGHTS_SPEED, LIGHTS_CHANNEL);
    s_duty = duty;
}

esp_err_t lights_init(void)
{
    const ledc_timer_config_t timer = {
        .speed_mode = LIGHTS_SPEED,
        .duty_resolution = LIGHTS_BITS,
        .timer_num = LIGHTS_TIMER,
        .freq_hz = BOARD_LIGHTS_PWM_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    esp_err_t err = ledc_timer_config(&timer);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "timer config failed: %s", esp_err_to_name(err));
        return err;
    }

    const ledc_channel_config_t channel = {
        .gpio_num = BOARD_LIGHTS_GPIO,
        .speed_mode = LIGHTS_SPEED,
        .channel = LIGHTS_CHANNEL,
        .timer_sel = LIGHTS_TIMER,
        .duty = 0,
        .hpoint = 0,
    };
    err = ledc_channel_config(&channel);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "channel config failed: %s", esp_err_to_name(err));
        return err;
    }
    s_duty = 0;
    s_ready = true;

    ESP_LOGI(TAG, "mode %s brightness %d hz %.1f", lights_mode_name(s_settings.mode),
             s_settings.brightness, (double)s_settings.hz);
    return ESP_OK;
}

/* Called from the control loop only. */
void lights_update(void)
{
    portENTER_CRITICAL(&s_mux);
    lights_status_t settings = s_settings;
    int64_t blink_start_us = s_blink_start_us;
    portEXIT_CRITICAL(&s_mux);

    bool lit = false;
    if (settings.mode == LIGHTS_SOLID) {
        lit = true;
    } else if (settings.mode == LIGHTS_BLINK) {
        int64_t period_us = (int64_t)(1000000.0f / settings.hz);
        int64_t phase_us = (esp_timer_get_time() - blink_start_us) % period_us;
        lit = phase_us < period_us / 2;
    }

    const uint32_t max_duty = (1U << LIGHTS_BITS) - 1;
    output_duty(lit ? (max_duty * (uint32_t)settings.brightness) / 100U : 0U);
}

void lights_set(const lights_status_t *settings)
{
    if (settings == NULL) {
        return;
    }
    lights_status_t next = *settings;
    if (next.mode != LIGHTS_SOLID && next.mode != LIGHTS_BLINK) {
        next.mode = LIGHTS_OFF;
    }
    if (next.brightness < 0) {
        next.brightness = 0;
    } else if (next.brightness > 100) {
        next.brightness = 100;
    }
    if (!(next.hz >= BOARD_LIGHTS_HZ_MIN)) {
        /* Also catches NaN. */
        next.hz = BOARD_LIGHTS_HZ_MIN;
    } else if (next.hz > BOARD_LIGHTS_HZ_MAX) {
        next.hz = BOARD_LIGHTS_HZ_MAX;
    }

    int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&s_mux);
    if (next.mode == LIGHTS_BLINK && s_settings.mode != LIGHTS_BLINK) {
        /* Start every blink with the lit half. */
        s_blink_start_us = now;
    }
    s_settings = next;
    portEXIT_CRITICAL(&s_mux);
}

void lights_get(lights_status_t *out)
{
    if (out == NULL) {
        return;
    }
    portENTER_CRITICAL(&s_mux);
    *out = s_settings;
    portEXIT_CRITICAL(&s_mux);
}

const char *lights_mode_name(lights_mode_t mode)
{
    switch (mode) {
    case LIGHTS_SOLID:
        return "solid";
    case LIGHTS_BLINK:
        return "blink";
    default:
        return "off";
    }
}

bool lights_mode_parse(const char *name, lights_mode_t *out)
{
    if (name == NULL || out == NULL) {
        return false;
    }
    if (strcmp(name, "off") == 0) {
        *out = LIGHTS_OFF;
    } else if (strcmp(name, "solid") == 0) {
        *out = LIGHTS_SOLID;
    } else if (strcmp(name, "blink") == 0) {
        *out = LIGHTS_BLINK;
    } else {
        return false;
    }
    return true;
}
