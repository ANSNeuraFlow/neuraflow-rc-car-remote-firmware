idf_component_register(SRCS "main.c" "control_mux.c" "esc.c" "steering.c" "lights.c" "channel_wifi.c"
                    INCLUDE_DIRS "."
                    EMBED_FILES "web/index.html"
                    PRIV_REQUIRES esp_wifi esp_http_server nvs_flash
                                  esp_driver_ledc esp_driver_gpio esp_timer
                                  esp_netif esp_event)
