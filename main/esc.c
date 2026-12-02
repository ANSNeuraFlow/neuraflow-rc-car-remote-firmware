#include "esc.h"

#include <math.h>

#include "board.h"
#include "driver/ledc.h"
#include "esp_log.h"
#include "esp_timer.h"

/*
 * Hobbywing QuicRun 1625 brushed ESC on BOARD_ESC_PWM_GPIO, standard RC PWM.
 *
 * The ESC only arms after it has seen a steady neutral pulse, so neutral is
 * held for BOARD_ESC_ARM_MS after boot and throttle is ignored until then.
 * Throttle -1..1 maps linearly onto MIN..NEUTRAL..MAX. Brake vs. reverse is the
 * ESC's own logic (first pull back brakes, second pull after neutral reverses).
 */

static const char *TAG = "esc";

static const ledc_mode_t ESC_MODE = LEDC_LOW_SPEED_MODE;
static const ledc_timer_t ESC_TIMER = LEDC_TIMER_0;
static const ledc_channel_t ESC_CHANNEL = LEDC_CHANNEL_0;
static const ledc_timer_bit_t ESC_BITS = LEDC_TIMER_15_BIT;

static bool s_ready;
static bool s_armed;
static int64_t s_arm_at_us;
static volatile int s_pulse_us = BOARD_ESC_US_NEUTRAL;

static void output_pulse(int pulse_us)
{
    if (pulse_us < BOARD_ESC_US_MIN) {
        pulse_us = BOARD_ESC_US_MIN;
    } else if (pulse_us > BOARD_ESC_US_MAX) {
        pulse_us = BOARD_ESC_US_MAX;
    }
    if (pulse_us == s_pulse_us) {
        return;
    }
    const uint32_t ticks = 1U << ESC_BITS;
    uint32_t duty = (uint32_t)(((uint64_t)pulse_us * ticks * BOARD_ESC_PWM_HZ) / 1000000ULL);
    if (duty >= ticks) {
        duty = ticks - 1;
    }
    ledc_set_duty(ESC_MODE, ESC_CHANNEL, duty);
    ledc_update_duty(ESC_MODE, ESC_CHANNEL);
    s_pulse_us = pulse_us;
}

esp_err_t esc_init(void)
{
    const ledc_timer_config_t timer = {
        .speed_mode = ESC_MODE,
        .duty_resolution = ESC_BITS,
        .timer_num = ESC_TIMER,
        .freq_hz = BOARD_ESC_PWM_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    esp_err_t err = ledc_timer_config(&timer);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "timer config failed: %s", esp_err_to_name(err));
        return err;
    }

    const uint32_t ticks = 1U << ESC_BITS;
    const ledc_channel_config_t channel = {
        .gpio_num = BOARD_ESC_PWM_GPIO,
        .speed_mode = ESC_MODE,
        .channel = ESC_CHANNEL,
        .timer_sel = ESC_TIMER,
        .duty = (uint32_t)(((uint64_t)BOARD_ESC_US_NEUTRAL * ticks * BOARD_ESC_PWM_HZ) / 1000000ULL),
        .hpoint = 0,
    };
    err = ledc_channel_config(&channel);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "channel config failed: %s", esp_err_to_name(err));
        return err;
    }

    s_pulse_us = BOARD_ESC_US_NEUTRAL;
    s_arm_at_us = esp_timer_get_time() + (int64_t)BOARD_ESC_ARM_MS * 1000;
    s_armed = false;
    s_ready = true;
    ESP_LOGI(TAG, "GPIO%d, neutral %d us, arming for %d ms", BOARD_ESC_PWM_GPIO,
             BOARD_ESC_US_NEUTRAL, BOARD_ESC_ARM_MS);
    return ESP_OK;
}

bool esc_is_armed(void)
{
    return s_armed;
}

int esc_get_pulse_us(void)
{
    return s_pulse_us;
}

/* Called from the control loop only. */
void esc_set_throttle(float throttle)
{
    if (!s_ready) {
        return;
    }
    if (!s_armed) {
        if (esp_timer_get_time() < s_arm_at_us) {
            output_pulse(BOARD_ESC_US_NEUTRAL);
            return;
        }
        s_armed = true;
        ESP_LOGI(TAG, "armed");
    }

    if (!(throttle >= -1.0f)) {
        /* Also catches NaN. */
        throttle = throttle < -1.0f ? -1.0f : 0.0f;
    } else if (throttle > 1.0f) {
        throttle = 1.0f;
    }

    int span = throttle >= 0.0f ? BOARD_ESC_US_MAX - BOARD_ESC_US_NEUTRAL
                                : BOARD_ESC_US_NEUTRAL - BOARD_ESC_US_MIN;
    output_pulse(BOARD_ESC_US_NEUTRAL + (int)lroundf(throttle * (float)span));
}
