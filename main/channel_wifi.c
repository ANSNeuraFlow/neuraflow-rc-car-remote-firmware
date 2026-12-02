#include "channel_wifi.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "board.h"
#include "esc.h"
#include "lights.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "steering.h"

/*
 * Wi-Fi access point + web app. The page is served at http://192.168.4.1/ and
 * talks to the firmware over the /ws WebSocket:
 *
 *   {"t": throttle, "s": steering}       drive command, -1..1, streamed ~30 Hz
 *   {"cmd": "...", ...}                  settings and calibration, see handle_command()
 *
 * The firmware pushes a status JSON to every client every BOARD_STATUS_PERIOD_MS.
 */

static const char *TAG = "wifi_ap";

#define WS_MAX_PAYLOAD 160
#define WS_MAX_CLIENTS 8

extern const uint8_t web_index_html_start[] asm("_binary_index_html_start");
extern const uint8_t web_index_html_end[] asm("_binary_index_html_end");

static httpd_handle_t s_server;
static bool s_started;
static volatile bool s_steer_test;
static volatile bool s_cal_error;
static volatile int s_hold_dir;
static volatile int64_t s_hold_until_us;

static esp_err_t channel_start(control_channel_t *self);
static esp_err_t channel_stop(control_channel_t *self);

static control_channel_t s_channel = {
    .name = "wifi",
    .priority = 10,
    .start = channel_start,
    .stop = channel_stop,
};

_Static_assert(sizeof(BOARD_WIFI_PASS) - 1 >= 8, "WPA2 password must be at least 8 characters");

static const char *skip_key(const char *json, const char *key)
{
    char pattern[24];
    snprintf(pattern, sizeof(pattern), "\"%s\"", key);
    const char *found = strstr(json, pattern);
    if (found == NULL) {
        return NULL;
    }
    found += strlen(pattern);
    while (*found == ' ' || *found == '\t' || *found == ':') {
        found++;
    }
    return found;
}

static bool json_get_number(const char *json, const char *key, float *out)
{
    const char *value = skip_key(json, key);
    if (value == NULL) {
        return false;
    }
    char *end = NULL;
    float parsed = strtof(value, &end);
    if (end == value || !isfinite(parsed)) {
        return false;
    }
    *out = parsed;
    return true;
}

static bool json_get_string(const char *json, const char *key, char *out, size_t out_len)
{
    const char *value = skip_key(json, key);
    if (value == NULL || *value != '"' || out_len == 0) {
        return false;
    }
    value++;
    size_t i = 0;
    while (value[i] != '\0' && value[i] != '"') {
        if (i + 1 >= out_len) {
            return false;
        }
        out[i] = value[i];
        i++;
    }
    if (value[i] != '"') {
        return false;
    }
    out[i] = '\0';
    return true;
}

static bool json_get_bool(const char *json, const char *key, bool *out)
{
    const char *value = skip_key(json, key);
    if (value == NULL) {
        return false;
    }
    if (strncmp(value, "true", 4) == 0) {
        *out = true;
        return true;
    }
    if (strncmp(value, "false", 5) == 0) {
        *out = false;
        return true;
    }
    return false;
}

static void handle_command(const char *json)
{
    char cmd[16];
    if (!json_get_string(json, "cmd", cmd, sizeof(cmd))) {
        return;
    }
    if (strcmp(cmd, "cal") == 0) {
        char point[12];
        if (json_get_string(json, "point", point, sizeof(point))) {
            steering_capture(point);
            s_cal_error = false;
        }
    } else if (strcmp(cmd, "save") == 0) {
        s_cal_error = steering_save() != ESP_OK;
    } else if (strcmp(cmd, "invert") == 0) {
        bool on = false;
        if (json_get_bool(json, "on", &on)) {
            steering_set_invert(on);
        }
    } else if (strcmp(cmd, "calib") == 0) {
        bool on = false;
        if (json_get_bool(json, "on", &on)) {
            if (on) {
                /* Calibration owns the servo: drop any full-lock hold. */
                s_hold_dir = 0;
            }
            s_cal_error = false;
            steering_set_calibrating(on);
        }
    } else if (strcmp(cmd, "calib_us") == 0) {
        float us = 0.0f;
        if (json_get_number(json, "us", &us)) {
            steering_set_calib_pulse((int)lroundf(us));
        }
    } else if (strcmp(cmd, "hold") == 0) {
        float dir = 0.0f;
        if (json_get_number(json, "dir", &dir)) {
            int d = dir > 0.5f ? 1 : (dir < -0.5f ? -1 : 0);
            s_hold_until_us = esp_timer_get_time() + (int64_t)BOARD_STEER_HOLD_MS * 1000;
            s_hold_dir = d;
            ESP_LOGI(TAG, "steer hold %d", d);
        }
    } else if (strcmp(cmd, "steer_test") == 0) {
        bool on = false;
        if (json_get_bool(json, "on", &on)) {
            s_steer_test = on;
        }
    } else if (strcmp(cmd, "lights") == 0) {
        lights_status_t lights = {0};
        lights_get(&lights);
        char mode[8];
        if (json_get_string(json, "mode", mode, sizeof(mode))) {
            lights_mode_parse(mode, &lights.mode);
        }
        float value = 0.0f;
        if (json_get_number(json, "bri", &value)) {
            lights.brightness = (int)lroundf(value);
        }
        if (json_get_number(json, "hz", &value)) {
            lights.hz = value;
        }
        lights_set(&lights);
    }
}

static void handle_message(const char *json)
{
    if (skip_key(json, "cmd") != NULL) {
        handle_command(json);
        return;
    }
    control_command_t command = {0};
    if (json_get_number(json, "t", &command.throttle) &&
        json_get_number(json, "s", &command.steering)) {
        control_mux_submit(&s_channel, &command);
    }
}

/* Runs in the httpd task (queued by status_task). */
static void send_status(void *arg)
{
    (void)arg;
    if (s_server == NULL) {
        return;
    }

    steering_status_t status = {0};
    lights_status_t lights = {0};
    steering_get_status(&status);
    lights_get(&lights);
    float hold = 0.0f;
    int hold_s = 0;
    if (channel_wifi_steer_hold(&hold)) {
        hold_s = (int)((s_hold_until_us - esp_timer_get_time() + 999999) / 1000000);
    }
    char body[400];
    int length = snprintf(body, sizeof(body),
                          "{\"us\":%d,\"left\":%d,\"center\":%d,\"right\":%d,"
                          "\"cal\":%s,\"inv\":%s,\"calib\":%s,\"calerr\":%s,"
                          "\"armed\":%s,\"esc\":%d,\"test\":%s,"
                          "\"hold\":%d,\"hold_s\":%d,"
                          "\"light\":\"%s\",\"bri\":%d,\"hz\":%.1f}",
                          status.pulse_us, status.left, status.center, status.right,
                          status.calibrated ? "true" : "false", status.invert ? "true" : "false",
                          status.calibrating ? "true" : "false", s_cal_error ? "true" : "false",
                          esc_is_armed() ? "true" : "false", esc_get_pulse_us(),
                          s_steer_test ? "true" : "false", (int)hold, hold_s,
                          lights_mode_name(lights.mode), lights.brightness, (double)lights.hz);
    if (length < 0 || (size_t)length >= sizeof(body)) {
        return;
    }

    httpd_ws_frame_t frame = {
        .type = HTTPD_WS_TYPE_TEXT,
        .payload = (uint8_t *)body,
        .len = (size_t)length,
    };
    int fds[WS_MAX_CLIENTS];
    size_t count = WS_MAX_CLIENTS;
    if (httpd_get_client_list(s_server, &count, fds) != ESP_OK) {
        return;
    }
    for (size_t i = 0; i < count; i++) {
        if (httpd_ws_get_fd_info(s_server, fds[i]) == HTTPD_WS_CLIENT_WEBSOCKET) {
            httpd_ws_send_frame_async(s_server, fds[i], &frame);
        }
    }
}

static void status_task(void *arg)
{
    (void)arg;
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(BOARD_STATUS_PERIOD_MS));
        if (s_server != NULL) {
            httpd_queue_work(s_server, send_status, NULL);
        }
    }
}

static esp_err_t index_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, (const char *)web_index_html_start,
                           web_index_html_end - web_index_html_start);
}

static esp_err_t ws_handler(httpd_req_t *req)
{
    if (req->method == HTTP_GET) {
        /* WebSocket handshake, nothing to read yet. */
        return ESP_OK;
    }

    httpd_ws_frame_t frame = {0};
    esp_err_t err = httpd_ws_recv_frame(req, &frame, 0);
    if (err != ESP_OK) {
        return err;
    }
    if (frame.len > WS_MAX_PAYLOAD) {
        /* Closing the socket also drops the unread payload. */
        return ESP_ERR_INVALID_SIZE;
    }
    uint8_t payload[WS_MAX_PAYLOAD + 1];
    if (frame.len > 0) {
        frame.payload = payload;
        err = httpd_ws_recv_frame(req, &frame, frame.len);
        if (err != ESP_OK) {
            return err;
        }
    }
    if (frame.type == HTTPD_WS_TYPE_TEXT) {
        payload[frame.len] = '\0';
        handle_message((const char *)payload);
    }
    return ESP_OK;
}

static esp_err_t start_ap(void)
{
    esp_err_t err = esp_netif_init();
    if (err != ESP_OK) {
        return err;
    }
    err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        return err;
    }
    if (esp_netif_create_default_wifi_ap() == NULL) {
        return ESP_FAIL;
    }

    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    err = esp_wifi_init(&init);
    if (err != ESP_OK) {
        return err;
    }

    wifi_config_t config = {
        .ap = {
            .ssid = BOARD_WIFI_SSID,
            .ssid_len = sizeof(BOARD_WIFI_SSID) - 1,
            .password = BOARD_WIFI_PASS,
            .channel = BOARD_WIFI_CHANNEL,
            .max_connection = BOARD_WIFI_MAX_CONN,
            .authmode = WIFI_AUTH_WPA2_PSK,
        },
    };
    err = esp_wifi_set_mode(WIFI_MODE_AP);
    if (err == ESP_OK) {
        err = esp_wifi_set_config(WIFI_IF_AP, &config);
    }
    if (err == ESP_OK) {
        err = esp_wifi_start();
    }
    if (err == ESP_OK) {
        /* Modem sleep adds latency jitter to the control stream. */
        esp_wifi_set_ps(WIFI_PS_NONE);
        ESP_LOGI(TAG, "AP \"%s\" on channel %d, http://192.168.4.1/", BOARD_WIFI_SSID,
                 BOARD_WIFI_CHANNEL);
    }
    return err;
}

static esp_err_t start_server(void)
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.lru_purge_enable = true;
    esp_err_t err = httpd_start(&s_server, &config);
    if (err != ESP_OK) {
        s_server = NULL;
        return err;
    }

    static const httpd_uri_t index_uri = {
        .uri = "/",
        .method = HTTP_GET,
        .handler = index_handler,
    };
    static const httpd_uri_t ws_uri = {
        .uri = "/ws",
        .method = HTTP_GET,
        .handler = ws_handler,
        .is_websocket = true,
    };
    err = httpd_register_uri_handler(s_server, &index_uri);
    if (err == ESP_OK) {
        err = httpd_register_uri_handler(s_server, &ws_uri);
    }
    return err;
}

static esp_err_t channel_start(control_channel_t *self)
{
    (void)self;
    if (s_started) {
        return ESP_OK;
    }
    esp_err_t err = start_ap();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "AP start failed: %s", esp_err_to_name(err));
        return err;
    }
    err = start_server();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "HTTP server start failed: %s", esp_err_to_name(err));
        return err;
    }
    if (xTaskCreate(status_task, "ws_status", 3072, NULL, 4, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    s_started = true;
    return ESP_OK;
}

static esp_err_t channel_stop(control_channel_t *self)
{
    (void)self;
    return ESP_ERR_NOT_SUPPORTED;
}

control_channel_t *channel_wifi_get(void)
{
    return &s_channel;
}

bool channel_wifi_steer_hold(float *steering)
{
    int dir = s_hold_dir;
    if (dir == 0) {
        return false;
    }
    if (esp_timer_get_time() >= s_hold_until_us) {
        s_hold_dir = 0;
        ESP_LOGI(TAG, "steer hold expired");
        return false;
    }
    if (steering != NULL) {
        *steering = (float)dir;
    }
    return true;
}

bool channel_wifi_steer_test(void)
{
    return s_steer_test;
}
