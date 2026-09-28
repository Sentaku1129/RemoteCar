/**
 * @file bsp_ota.c
 * @brief 固件 OTA 升级（MQTT code=600 触发）
 *
 * 消息格式（服务端后台「设备管理 → OTA」下发）:
 *   {"code":600,"url":"https://ota.sentaku.trade/firmware/xxx.bin"}
 *
 * 流程: 解析 url -> esp_https_ota 流式下载写入 ota 分区 -> 校验 -> 重启进新固件
 * 失败自动回滚（不重启，继续跑旧固件）。
 */
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_log.h"
#include "esp_https_ota.h"
#include "esp_ota_ops.h"

#include "bsp_ota.h"

static const char *TAG = "bsp_ota";

#define OTA_TASK_STACK (8 * 1024)
#define OTA_HTTP_TIMEOUT_MS (15000)

void ota_start(const char *url)
{
    if (url == NULL || url[0] == '\0')
    {
        ESP_LOGE(TAG, "ota url empty");
        return;
    }

    ESP_LOGI(TAG, "OTA start: %s", url);
    ESP_LOGI(TAG, "free heap: %u bytes", (unsigned)esp_get_free_heap_size());

    esp_http_client_config_t http_cfg = {
        .url = url,
        .timeout_ms = OTA_HTTP_TIMEOUT_MS,
        .keep_alive_enable = true,
        /* ota.sentaku.trade 证书链校验关闭（sdkconfig: ESP_TLS_INSECURE） */
        .skip_cert_common_name_check = true,
    };

    esp_https_ota_config_t ota_cfg = {
        .http_config = &http_cfg,
    };

    esp_err_t ret = esp_https_ota(&ota_cfg);
    if (ret == ESP_OK)
    {
        const esp_partition_t *running = esp_ota_get_running_partition();
        esp_app_desc_t app_desc;
        esp_ota_get_partition_description(running, &app_desc);
        ESP_LOGI(TAG, "OTA success, new version: %s, restarting...", app_desc.version);
        vTaskDelay(pdMS_TO_TICKS(500)); /* 让日志刷完 */
        esp_restart();
    }
    else
    {
        ESP_LOGE(TAG, "OTA failed: %s, keep old firmware", esp_err_to_name(ret));
        /* 不重启: 应用层标记 OTA 失败，仍运行旧固件 */
    }
}

void ota_start_async(const char *url)
{
    /* 拷贝 url 到堆上，避免任务里引用失效（MQTT 回调的 data 生命周期短） */
    char *url_copy = strdup(url);
    if (url_copy == NULL)
    {
        ESP_LOGE(TAG, "url dup failed");
        return;
    }

    if (xTaskCreate(ota_task, "ota_task", OTA_TASK_STACK, url_copy, 5, NULL) != pdPASS)
    {
        ESP_LOGE(TAG, "ota task create failed");
        free(url_copy);
    }
}

void ota_task(void *arg)
{
    char *url = (char *)arg;
    ota_start(url);
    free(url);
    vTaskDelete(NULL);
}
