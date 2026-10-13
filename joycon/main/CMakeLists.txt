set (srcs
    "main.c"
    "bsp_joystick.c"
    "bsp_display.c"
    "bsp_key_fsm.c"
    "bsp_dns.c"
    "bsp_http.c"
    "bsp_espnow.c"
    "bsp_stun.c"
    "bsp_ota.c"
)

set (res
            res/root.html
)

idf_component_register(SRCS ${srcs}
                    PRIV_REQUIRES spi_flash driver esp_adc nvs_flash esp_wifi esp_http_server json mqtt esp_http_client esp_timer ali-iot esp_https_ota app_update
                    INCLUDE_DIRS "include"
                    EMBED_FILES ${res})
