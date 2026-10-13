set(COMPONENT_SRCS "bsp_ota.c" "bsp_espnow.c" "bsp_stun.c" "bsp_dns.c" "bsp_http.c" "bsp_motor.c" "bsp_servo.c" "bsp_light.c" "main.c")

set(RES_FILES
    "res/root.html"
)
idf_component_register(SRCS ${COMPONENT_SRCS}
                    EMBED_FILES ${RES_FILES}
                    INCLUDE_DIRS "include"
                    PRIV_REQUIRES spi_flash driver esp_adc nvs_flash esp_wifi esp_http_server json mqtt esp_http_client esp_timer ali-iot esp_https_ota app_update)

# 电机驱动芯片选择: 默认 L298N; 配置 MOTOR_DRIVER=BTN7960 时启用 BTN7960B/BTS7960 H 桥
# 用法: idf.py -D MOTOR_DRIVER=BTN7960 build  (或在此处取消下一行注释)
# set(MOTOR_DRIVER BTN7960)
# BTN7960B 接线: RPWM/LPWM = 25/26(左电机) 32/33(右电机), R_EN/L_EN 全部接 3.3V
# 注意: bsp_motor.h 顶部直接定义 MOTOR_DRIVER_BTN7960 也能开启(优先级更高, 二选一)
if(MOTOR_DRIVER STREQUAL "BTN7960")
    target_compile_definitions(${COMPONENT_LIB} PRIVATE MOTOR_DRIVER_BTN7960)
    message(STATUS ">>> Motor driver: BTN7960B/BTS7960 H-bridge (RPWM/LPWM dual PWM)")
else()
    message(STATUS ">>> Motor driver: L298N (GPIO dir + single PWM)")
endif()
