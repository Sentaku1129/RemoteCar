#include "bsp_light.h"

#include "sdkconfig.h"
#include "esp_log.h"
#include "driver/gpio.h"

static const char *TAG = "bsp_light";

static bool s_light_on = false;

void bsp_light_init(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = 1ULL << LIGHT_RELAY_GPIO,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io_conf));

    /* 上电默认关灯 */
    gpio_set_level(LIGHT_RELAY_GPIO, 0);
    s_light_on = false;

    ESP_LOGI(TAG, "light relay init ok: gpio=%d (low level trigger default off)", LIGHT_RELAY_GPIO);
}

void bsp_light_set(bool on)
{
    gpio_set_level(LIGHT_RELAY_GPIO, on ? 1 : 0);
    s_light_on = on;

    ESP_LOGI(TAG, "light %s", on ? "ON" : "OFF");
}

bool bsp_light_get(void)
{
    return s_light_on;
}
