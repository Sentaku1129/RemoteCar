#include <string.h>
#include <stdlib.h>
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_now.h"
#include "esp_mac.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#include "bsp_espnow.h"

static const char *TAG = "ESPNOW";

bool g_espnow_link_ok = false;
espnow_link_t g_espnow_link = ESPNOW_LINK_CLOUD;

static QueueHandle_t s_espnow_tx_queue = NULL;
static QueueHandle_t s_espnow_rx_queue = NULL;
static TaskHandle_t s_recv_task_handle = NULL;
static TaskHandle_t s_send_task_handle = NULL;
static bool s_espnow_inited = false;
static volatile bool s_espnow_stopped = false; /* 软停机标志: 任务保留但不再收发 */
static uint8_t s_peer_mac[ESP_NOW_ETH_ALEN] = {0};
static bool s_peer_valid = false;
static espnow_role_t s_role = ESPNOW_ROLE_INITIATOR;
static void (*s_parser)(const char *) = NULL;

/* 心跳探测包: 遥控器发, 车原样应答 */
static const char *s_probe_json = "{\"code\":100}";

/* 本轮探测是否收到应答 (send_task 清零, recv_task 置位) */
static volatile bool s_probe_acked = false;

/* 收包结构: 回调上下文不能做业务, 只拷贝入队 */
typedef struct
{
    uint8_t mac[ESP_NOW_ETH_ALEN];
    int len;
    uint8_t data[ESP_NOW_MAX_DATA_LEN];
} espnow_rx_pkt_t;

/* ---------------- MAC 字符串解析 ---------------- */
static bool mac_str_to_bytes(const char *str, uint8_t *out)
{
    if (str == NULL || strlen(str) != 12)
    {
        return false;
    }
    for (int i = 0; i < 6; i++)
    {
        char byte[3] = {str[i * 2], str[i * 2 + 1], 0};
        char *end = NULL;
        long v = strtol(byte, &end, 16);
        if (end == byte || *end != '\0' || v < 0 || v > 255)
        {
            return false;
        }
        out[i] = (uint8_t)v;
    }
    return true;
}
/* ---------------- 发送回调: 发送失败时输出诊断 ---------------- */
static void espnow_send_cb(const uint8_t *mac_addr, esp_now_send_status_t status)
{
    if (status != ESP_NOW_SEND_SUCCESS)
    {
        /* 持续 FAIL 说明对端不可达: MAC 错误 / 信道不一致 / 对端休眠 */
        ESP_LOGW(TAG, "send to %02X%02X%02X%02X%02X%02X fail (status=%d)",
                 mac_addr[0], mac_addr[1], mac_addr[2], mac_addr[3], mac_addr[4], mac_addr[5], status);
    }
}
/* ---------------- 接收回调 (WiFi 任务上下文) ---------------- */
static void espnow_recv_cb(const esp_now_recv_info_t *info, const uint8_t *data, int len)
{
    if (len <= 0 || len > ESP_NOW_MAX_DATA_LEN || s_espnow_rx_queue == NULL)
    {
        return;
    }

    espnow_rx_pkt_t pkt = {0};
    memcpy(pkt.mac, info->src_addr, ESP_NOW_ETH_ALEN);
    pkt.len = len;
    memcpy(pkt.data, data, len);

    /* 队列满则丢弃最旧的一包, 保证最新指令能进队 */
    if (xQueueSend(s_espnow_rx_queue, &pkt, 0) != pdTRUE)
    {
        espnow_rx_pkt_t dummy;
        xQueueReceive(s_espnow_rx_queue, &dummy, 0);
        xQueueSend(s_espnow_rx_queue, &pkt, 0);
    }
}

/* ---------------- 接收处理任务: 解析 + 心跳应答 ----------------
 * 心跳机制 (code:100):
 *   遥控器(INITIATOR): 周期发探测包, 收到应答置链路可用; 连续超时回落云端
 *   车(RESPONDER):     收到探测包立即原样应答, 不维护链路状态 */
static void espnow_recv_task(void *arg)
{
    espnow_rx_pkt_t pkt;
    while (1)
    {
        if (xQueueReceive(s_espnow_rx_queue, &pkt, portMAX_DELAY) == pdTRUE)
        {
            /* null 终结 */
            if (pkt.len >= ESP_NOW_MAX_DATA_LEN)
            {
                pkt.len = ESP_NOW_MAX_DATA_LEN - 1;
            }
            pkt.data[pkt.len] = 0;

            /* 校验来源: 只认绑定的对端 */
            if (s_peer_valid && !s_espnow_stopped && memcmp(pkt.mac, s_peer_mac, ESP_NOW_ETH_ALEN) == 0)
            {
                /* 心跳包: {"code":100}, 只用于保活, 不进业务解析 */
                if (strstr((char *)pkt.data, "\"code\":100") != NULL)
                {
                    s_probe_acked = true;
                    if (s_role == ESPNOW_ROLE_RESPONDER)
                    {
                        /* 车端应答探测: 直接回, 避免额外排队延迟 */
                        esp_now_send(s_peer_mac, (const uint8_t *)s_probe_json, strlen(s_probe_json));
                    }
                    else if (!g_espnow_link_ok)
                    {
                        g_espnow_link_ok = true;
                        g_espnow_link = ESPNOW_LINK_LOCAL;
                        ESP_LOGI(TAG, "local link UP, switch to esp-now");
                    }
                }
                else if (s_parser != NULL)
                {
                    s_parser((char *)pkt.data);
                }
            }
        }
    }
}

/* ---------------- 发送任务: 串行发送 + 心跳探测(仅遥控器) ---------------- */
static void espnow_send_task(void *arg)
{
    espnow_msg_t msg;
    TickType_t last_probe = 0;
    uint32_t probe_timeout_cnt = 0;

    while (1)
    {
        TickType_t now = xTaskGetTickCount();

        if (s_role == ESPNOW_ROLE_INITIATOR && !s_espnow_stopped)
        {
            if (g_espnow_link_ok)
            {
                /* 链路已建立: 周期发探测包, 连续 N 轮无应答判定失效 */
                if (now - last_probe >= pdMS_TO_TICKS(ESPNOW_PROBE_INTERVAL_MS))
                {
                    last_probe = now;

                    /* 先结算上一轮探测结果 (应答有整个周期的时间窗口到达) */
                    if (!s_probe_acked)
                    {
                        if (++probe_timeout_cnt >= ESPNOW_PROBE_TIMEOUT_CNT)
                        {
                            ESP_LOGW(TAG, "local link lost (probe timeout x%u), fallback to cloud", (unsigned)probe_timeout_cnt);
                            g_espnow_link_ok = false;
                            g_espnow_link = ESPNOW_LINK_CLOUD;
                            probe_timeout_cnt = 0;
                        }
                    }
                    else
                    {
                        probe_timeout_cnt = 0;
                    }

                    /* 发起本轮探测 */
                    s_probe_acked = false;
                    esp_now_send(s_peer_mac, (const uint8_t *)s_probe_json, strlen(s_probe_json));
                }
            }
            else
            {
                /* 云端模式: 低频重试本地链路 */
                if (s_peer_valid && now - last_probe >= pdMS_TO_TICKS(ESPNOW_LINK_RETRY_MS))
                {
                    last_probe = now;
                    s_probe_acked = false;
                    esp_now_send(s_peer_mac, (const uint8_t *)s_probe_json, strlen(s_probe_json));
                }
            }
        }

        /* --- 发送业务消息 --- */
        if (xQueueReceive(s_espnow_tx_queue, &msg, pdMS_TO_TICKS(50)) == pdTRUE)
        {
            if (msg.data != NULL)
            {
                if (s_espnow_stopped || !s_peer_valid || esp_now_send(s_peer_mac, (const uint8_t *)msg.data, strlen(msg.data)) != ESP_OK)
                {
                    ESP_LOGW(TAG, "espnow send fail, drop msg");
                }
                if (msg.dynamic)
                {
                    free(msg.data);
                }
            }
        }
    }
}

/* ---------------- 对外接口 ---------------- */
esp_err_t espnow_init(const char *peer_mac_str, espnow_role_t role, void (*parser)(const char *))
{
    if (s_espnow_inited)
    {
        return ESP_OK;
    }

    if (peer_mac_str == NULL || strlen(peer_mac_str) == 0)
    {
        ESP_LOGW(TAG, "no peer mac, espnow disabled");
        return ESP_ERR_INVALID_ARG;
    }

    if (!mac_str_to_bytes(peer_mac_str, s_peer_mac))
    {
        ESP_LOGE(TAG, "peer mac invalid: %s", peer_mac_str);
        return ESP_ERR_INVALID_ARG;
    }

    if (s_recv_task_handle == NULL && s_send_task_handle == NULL)
    {
        /* 首次初始化: 创建任务与队列 */
        esp_err_t ret = esp_now_init();
        if (ret != ESP_OK)
        {
            ESP_LOGE(TAG, "esp_now_init fail: %s", esp_err_to_name(ret));
            return ret;
        }

        /* 关键: 关闭 WiFi 省电! 默认 WIFI_PS_MIN_MODEM 下射频间歇休眠,
         * ESP-NOW 单播帧大部分被丢弃, 链路永远建立不起来 */
        esp_wifi_set_ps(WIFI_PS_NONE);
        ESP_LOGI(TAG, "wifi power save disabled for esp-now");

        /* peer 配置: 信道 0 = 跟随当前 STA 信道 (同一路由器天然同信道) */
        esp_now_peer_info_t peer = {
            .channel = 0,
            .ifidx = WIFI_IF_STA,
            .encrypt = false,
        };
        memcpy(peer.peer_addr, s_peer_mac, ESP_NOW_ETH_ALEN);
        ret = esp_now_add_peer(&peer);
        if (ret != ESP_OK)
        {
            ESP_LOGE(TAG, "add peer fail: %s", esp_err_to_name(ret));
            esp_now_deinit();
            return ret;
        }

        s_espnow_tx_queue = xQueueCreate(8, sizeof(espnow_msg_t));
        s_espnow_rx_queue = xQueueCreate(4, sizeof(espnow_rx_pkt_t));
        ESP_ERROR_CHECK(esp_now_register_recv_cb(espnow_recv_cb));
        esp_now_register_send_cb(espnow_send_cb);

        /* 接收解析任务 + 发送任务 (esp_now_send 非线程安全, 必须串行化) */
        xTaskCreatePinnedToCore(espnow_recv_task, "espnow_recv", 1024 * 4, NULL, 5, &s_recv_task_handle, 0);
        xTaskCreatePinnedToCore(espnow_send_task, "espnow_send", 1024 * 4, NULL, 5, &s_send_task_handle, 0);
    }
    else
    {
        /* 软停机后重新启用: 更新 peer (可能已换了绑定的车) */
        esp_now_peer_info_t peer = {
            .channel = 0,
            .ifidx = WIFI_IF_STA,
            .encrypt = false,
        };
        memcpy(peer.peer_addr, s_peer_mac, ESP_NOW_ETH_ALEN);

        /* 若 peer 已存在则先删 (ESP_ERR_ESPNOW_EXIST) */
        if (esp_now_is_peer_exist(s_peer_mac))
        {
            esp_now_del_peer(s_peer_mac);
        }
        esp_err_t ret = esp_now_add_peer(&peer);
        if (ret != ESP_OK)
        {
            ESP_LOGE(TAG, "re-add peer fail: %s", esp_err_to_name(ret));
            return ret;
        }
    }

    s_role = role;
    s_parser = parser;
    s_peer_valid = true;
    s_espnow_inited = true;
    s_espnow_stopped = false;

    ESP_LOGI(TAG, "espnow inited (%s), peer: %02X%02X%02X%02X%02X%02X",
             s_role == ESPNOW_ROLE_INITIATOR ? "controller" : "car",
             s_peer_mac[0], s_peer_mac[1], s_peer_mac[2], s_peer_mac[3], s_peer_mac[4], s_peer_mac[5]);
    return ESP_OK;
}

void espnow_deinit(void)
{
    if (!s_espnow_inited)
    {
        return;
    }

    /* 先摘掉回调并标记反初始化, 任务随之自然退出阻塞 */
    s_espnow_inited = false;
    s_peer_valid = false;
    g_espnow_link_ok = false;
    g_espnow_link = ESPNOW_LINK_CLOUD;
    esp_wifi_set_ps(WIFI_PS_MIN_MODEM);
    esp_now_unregister_recv_cb();
    esp_now_deinit();

    /* 删除任务并回收队列, 避免重复 init/deinit 堆积 */
    if (s_recv_task_handle != NULL)
    {
        vTaskDelete(s_recv_task_handle);
        s_recv_task_handle = NULL;
    }
    if (s_send_task_handle != NULL)
    {
        vTaskDelete(s_send_task_handle);
        s_send_task_handle = NULL;
    }
    if (s_espnow_rx_queue != NULL)
    {
        vQueueDelete(s_espnow_rx_queue);
        s_espnow_rx_queue = NULL;
    }
    if (s_espnow_tx_queue != NULL)
    {
        vQueueDelete(s_espnow_tx_queue);
        s_espnow_tx_queue = NULL;
    }

    ESP_LOGI(TAG, "espnow deinit");
}

void espnow_soft_stop(void)
{
    if (!s_espnow_inited)
    {
        return;
    }

    s_espnow_stopped = true;
    s_espnow_inited = false;
    s_peer_valid = false;
    g_espnow_link_ok = false;
    g_espnow_link = ESPNOW_LINK_CLOUD;

    /* 恢复省电模式 (遥控器电池供电时降低功耗) */
    esp_wifi_set_ps(WIFI_PS_MIN_MODEM);

    ESP_LOGI(TAG, "espnow soft stop (tasks kept, link fallback to cloud)");
}

esp_err_t espnow_send_json(const char *json, bool dynamic)
{
    if (!s_espnow_inited || json == NULL)
    {
        if (dynamic && json != NULL)
        {
            free((void *)json);
        }
        return ESP_ERR_INVALID_STATE;
    }

    espnow_msg_t msg = {
        .data = (char *)json,
        .dynamic = dynamic,
    };

    if (xQueueSend(s_espnow_tx_queue, &msg, 0) != pdTRUE)
    {
        ESP_LOGW(TAG, "tx queue full, drop");
        if (dynamic)
        {
            free((void *)json);
        }
        return ESP_FAIL;
    }
    return ESP_OK;
}
