#include "board.h"
#include "channel_wifi.h"
#include "control_mux.h"
#include "esc.h"
#include "esp_log.h"
#include "lights.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "steering.h"

static const char *TAG = "rc";

static void control_loop(void)
{
    while (true) {
        control_command_t command = {0};
        bool fresh = control_mux_get(&command);
        if (!fresh && steering_is_calibrating()) {
            /* Link lost mid-calibration: leave the end stop, go back to center. */
            steering_set_calibrating(false);
        }
        float throttle = command.throttle;
        if (channel_wifi_steer_test() || steering_is_calibrating()) {
            throttle = 0.0f;
        }
        float steering = command.steering;
        channel_wifi_steer_hold(&steering);
        esc_set_throttle(throttle);
        steering_set_target(steering);
        lights_update();
        vTaskDelay(pdMS_TO_TICKS(BOARD_CONTROL_PERIOD_MS));
    }
}

void app_main(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    ESP_ERROR_CHECK(esc_init());
    ESP_ERROR_CHECK(steering_init());
    ESP_ERROR_CHECK(lights_init());
    ESP_ERROR_CHECK(control_mux_init());

    control_channel_t *wifi = channel_wifi_get();
    ESP_ERROR_CHECK(control_mux_register(wifi));
    ESP_ERROR_CHECK(wifi->start(wifi));

    ESP_LOGI(TAG, "control loop %d ms", BOARD_CONTROL_PERIOD_MS);
    control_loop();
}
