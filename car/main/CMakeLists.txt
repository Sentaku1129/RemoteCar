set(COMPONENT_SRCS "bsp_ota.c" "bsp_espnow.c" "bsp_dns.c" "bsp_http.c" "bsp_motor.c" "bsp_servo.c" "bsp_light.c" "main.c")

set(RES_FILES
    "res/root.html"
)
idf_component_register(SRCS ${COMPONENT_SRCS}
                    EMBED_FILES ${RES_FILES}
                    INCLUDE_DIRS "include"
                    PRIV_REQUIRES spi_flash driver esp_adc nvs_flash esp_wifi esp_http_server json mqtt esp_http_client esp_timer ali-iot esp_https_ota app_update)
