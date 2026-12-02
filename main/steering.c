#include "steering.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "board.h"
#include "driver/ledc.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "nvs.h"

/*
 * Standard PWM servo (EMAX ES08MD II) on BOARD_SERVO_GPIO.
 *
 * Normal mode: steering -1..1 maps onto the calibrated left/center/right
 * pulse widths. Without a saved calibration a narrow default range is used,
 * so the servo cannot drive the linkage into its end stops.
 *
 * Calibration mode (steering_set_calibrating(true)): the steering stick is
 * ignored and the servo holds the pulse set by steering_set_calib_pulse()
 * (BOARD_SERVO_US_MIN..MAX), so the operator can step towards an end stop and
 * steering_capture() stores the pulse that is currently being output.
 */

static const char *TAG = "steering";
static const char *NVS_NS = "servo";

static const ledc_mode_t SERVO_MODE = LEDC_LOW_SPEED_MODE;
static const ledc_timer_t SERVO_TIMER = LEDC_TIMER_1;
static const ledc_channel_t SERVO_CHANNEL = LEDC_CHANNEL_1;
static const ledc_timer_bit_t SERVO_BITS = LEDC_TIMER_15_BIT;

typedef struct {
    int left;
    int center;
    int right;
} steer_points_t;

static const steer_points_t DEFAULT_POINTS = {
    .left = BOARD_SERVO_US_CENTER - BOARD_SERVO_DEFAULT_SPAN,
    .center = BOARD_SERVO_US_CENTER,
    .right = BOARD_SERVO_US_CENTER + BOARD_SERVO_DEFAULT_SPAN,
};

static SemaphoreHandle_t s_lock;
static bool s_pwm_ready;
static uint32_t s_ticks;
static uint32_t s_freq_hz;
static steer_points_t s_pending;
static steer_points_t s_committed;
static bool s_committed_valid;
static bool s_invert;
static bool s_calibrating;
static int s_calib_us = BOARD_SERVO_US_CENTER;
static int s_pulse_us = BOARD_SERVO_US_CENTER;

static int clamp_us(int pulse_us)
{
    if (pulse_us < BOARD_SERVO_US_MIN) {
        return BOARD_SERVO_US_MIN;
    }
    if (pulse_us > BOARD_SERVO_US_MAX) {
        return BOARD_SERVO_US_MAX;
    }
    return pulse_us;
}

static bool points_valid(const steer_points_t *points)
{
    int left_span = abs(points->center - points->left);
    int right_span = abs(points->right - points->center);
    bool ordered = (points->left < points->center && points->center < points->right) ||
                   (points->left > points->center && points->center > points->right);
    bool in_range = clamp_us(points->left) == points->left &&
                    clamp_us(points->right) == points->right;
    return ordered && in_range && left_span >= BOARD_SERVO_MIN_SPAN &&
           right_span >= BOARD_SERVO_MIN_SPAN;
}

static uint32_t duty_for(int pulse_us)
{
    uint32_t duty = (uint32_t)(((uint64_t)pulse_us * s_ticks * s_freq_hz) / 1000000ULL);
    if (duty >= s_ticks) {
        duty = s_ticks - 1;
    }
    return duty;
}

/* Must be called with s_lock held: LEDC duty updates are not reentrant. */
static void output_pulse(int pulse_us)
{
    if (!s_pwm_ready) {
        return;
    }
    ledc_set_duty(SERVO_MODE, SERVO_CHANNEL, duty_for(clamp_us(pulse_us)));
    ledc_update_duty(SERVO_MODE, SERVO_CHANNEL);
}

/* Must be called with s_lock held. */
static int pulse_for(float steering)
{
    if (s_calibrating) {
        return s_calib_us;
    }
    if (s_invert) {
        steering = -steering;
    }
    const steer_points_t *points = s_committed_valid ? &s_committed : &DEFAULT_POINTS;
    int end = steering < 0.0f ? points->left : points->right;
    float amount = fabsf(steering);
    return points->center + (int)lroundf(amount * (float)(end - points->center));
}

static void load_calibration(void)
{
    nvs_handle_t nvs;
    if (nvs_open(NVS_NS, NVS_READONLY, &nvs) != ESP_OK) {
        return;
    }
    uint8_t invert = 0;
    if (nvs_get_u8(nvs, "inv", &invert) == ESP_OK) {
        s_invert = invert != 0;
    }
    int32_t left = 0;
    int32_t center = 0;
    int32_t right = 0;
    uint8_t ok = 0;
    if (nvs_get_u8(nvs, "ok", &ok) == ESP_OK && ok != 0 &&
        nvs_get_i32(nvs, "left", &left) == ESP_OK &&
        nvs_get_i32(nvs, "ctr", &center) == ESP_OK &&
        nvs_get_i32(nvs, "right", &right) == ESP_OK) {
        steer_points_t points = {.left = left, .center = center, .right = right};
        if (points_valid(&points)) {
            s_committed = points;
            s_committed_valid = true;
        } else {
            ESP_LOGW(TAG, "stored calibration %d/%d/%d rejected", (int)left, (int)center,
                     (int)right);
        }
    }
    nvs_close(nvs);
}

esp_err_t steering_init(void)
{
    if (s_lock == NULL) {
        s_lock = xSemaphoreCreateMutex();
        if (s_lock == NULL) {
            return ESP_ERR_NO_MEM;
        }
    }

    load_calibration();
    s_pending = s_committed_valid ? s_committed : DEFAULT_POINTS;
    s_pulse_us = s_pending.center;
    s_calib_us = s_pulse_us;

    s_ticks = 1U << SERVO_BITS;
    s_freq_hz = BOARD_SERVO_PWM_HZ;

    const ledc_timer_config_t timer = {
        .speed_mode = SERVO_MODE,
        .duty_resolution = SERVO_BITS,
        .timer_num = SERVO_TIMER,
        .freq_hz = BOARD_SERVO_PWM_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    esp_err_t err = ledc_timer_config(&timer);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "timer config failed: %s", esp_err_to_name(err));
        return err;
    }

    /* Start directly at center so the servo never sees a 0 us pulse. */
    const ledc_channel_config_t channel = {
        .gpio_num = BOARD_SERVO_GPIO,
        .speed_mode = SERVO_MODE,
        .channel = SERVO_CHANNEL,
        .timer_sel = SERVO_TIMER,
        .duty = duty_for(s_pulse_us),
        .hpoint = 0,
    };
    err = ledc_channel_config(&channel);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "channel config failed: %s", esp_err_to_name(err));
        return err;
    }
    s_pwm_ready = true;

    ESP_LOGI(TAG, "servo on GPIO%d, %d Hz, center %d us, calibrated=%d", BOARD_SERVO_GPIO,
             BOARD_SERVO_PWM_HZ, s_pulse_us, s_committed_valid);
    return ESP_OK;
}

void steering_set_target(float steering)
{
    if (!(steering >= -1.0f)) {
        /* Also catches NaN. */
        steering = steering < -1.0f ? -1.0f : 0.0f;
    } else if (steering > 1.0f) {
        steering = 1.0f;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    int pulse = clamp_us(pulse_for(steering));
    if (pulse != s_pulse_us) {
        s_pulse_us = pulse;
        output_pulse(pulse);
    }
    xSemaphoreGive(s_lock);
}

void steering_get_status(steering_status_t *status)
{
    if (status == NULL) {
        return;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    status->pulse_us = s_pulse_us;
    status->left = s_pending.left;
    status->center = s_pending.center;
    status->right = s_pending.right;
    status->calibrated = s_committed_valid;
    status->invert = s_invert;
    status->calibrating = s_calibrating;
    xSemaphoreGive(s_lock);
}

esp_err_t steering_capture(const char *point)
{
    if (point == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    esp_err_t result = ESP_OK;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (!s_calibrating) {
        result = ESP_ERR_INVALID_STATE;
    } else if (strcmp(point, "left") == 0) {
        s_pending.left = s_pulse_us;
    } else if (strcmp(point, "center") == 0) {
        s_pending.center = s_pulse_us;
    } else if (strcmp(point, "right") == 0) {
        s_pending.right = s_pulse_us;
    } else {
        result = ESP_ERR_INVALID_ARG;
    }
    xSemaphoreGive(s_lock);
    if (result == ESP_OK) {
        ESP_LOGI(TAG, "captured %s", point);
    }
    return result;
}

esp_err_t steering_save(void)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    steer_points_t points = s_pending;
    xSemaphoreGive(s_lock);

    if (!points_valid(&points)) {
        ESP_LOGW(TAG, "calibration %d/%d/%d rejected", points.left, points.center, points.right);
        return ESP_ERR_INVALID_STATE;
    }

    nvs_handle_t nvs;
    esp_err_t err = nvs_open(NVS_NS, NVS_READWRITE, &nvs);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_set_i32(nvs, "left", points.left);
    if (err == ESP_OK) {
        err = nvs_set_i32(nvs, "ctr", points.center);
    }
    if (err == ESP_OK) {
        err = nvs_set_i32(nvs, "right", points.right);
    }
    if (err == ESP_OK) {
        err = nvs_set_u8(nvs, "ok", 1);
    }
    if (err == ESP_OK) {
        err = nvs_commit(nvs);
    }
    nvs_close(nvs);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "calibration save failed: %s", esp_err_to_name(err));
        return err;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_committed = points;
    s_committed_valid = true;
    s_calibrating = false;
    xSemaphoreGive(s_lock);
    ESP_LOGI(TAG, "calibration saved: left %d, center %d, right %d", points.left, points.center,
             points.right);
    return ESP_OK;
}

esp_err_t steering_set_invert(bool invert)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_invert = invert;
    xSemaphoreGive(s_lock);

    nvs_handle_t nvs;
    esp_err_t err = nvs_open(NVS_NS, NVS_READWRITE, &nvs);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_set_u8(nvs, "inv", invert ? 1 : 0);
    if (err == ESP_OK) {
        err = nvs_commit(nvs);
    }
    nvs_close(nvs);
    return err;
}

void steering_set_calibrating(bool on)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (on && !s_calibrating) {
        /* Start from the current position so the servo does not jump. */
        s_calib_us = s_pulse_us;
    }
    s_calibrating = on;
    xSemaphoreGive(s_lock);
}

bool steering_is_calibrating(void)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool on = s_calibrating;
    xSemaphoreGive(s_lock);
    return on;
}

esp_err_t steering_set_calib_pulse(int pulse_us)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (!s_calibrating) {
        xSemaphoreGive(s_lock);
        return ESP_ERR_INVALID_STATE;
    }
    s_calib_us = clamp_us(pulse_us);
    s_pulse_us = s_calib_us;
    output_pulse(s_pulse_us);
    xSemaphoreGive(s_lock);
    return ESP_OK;
}
