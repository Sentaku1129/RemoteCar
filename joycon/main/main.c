#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_chip_info.h"
#include "esp_flash.h"
#include "esp_system.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_wifi.h"
#include "esp_mac.h"
#include "esp_http_server.h"
#include "mqtt_client.h"
#include "esp_http_client.h"
#include "esp_timer.h"
#include "cJSON.h"

#include "sign_api.h"
#include "bsp_key_fsm.h"
#include "bsp_config.h"
#include "bsp_joystick.h"
#include "bsp_dns.h"
#include "bsp_http.h"
#include "bsp_display.h"
#include "bsp_espnow.h"
#include "bsp_ota.h"
#include "bsp_stun.h"

/* bsp_display.c 中的 STUN 辅助函数 (static, 需跨文件引用故显式声明) */
extern void stun_report_mapping(void);
extern void stun_handle_peer_response(uint32_t peer_ip_host, uint16_t peer_port_host);

#define BEEP_GPIO GPIO_NUM_4

bool g_beep_status = true;
bool g_wifi_connected = false;
int g_wifi_con_status = 0;
int g_wifi_rssi = 0;
dev_config_t g_dev_config = {0};
bind_remote_dev_t g_bind_remote_dev = {.remote = {0}, .is_bind = false};
joy_adjust_value_t joy_adjust_offset_value = {0};
dev_mqtt_t g_dev_mqtt = {0};
esp_mqtt_client_handle_t g_mqtt_client = NULL;
esp_timer_handle_t g_reset_timer = NULL;

QueueHandle_t beep_queue = NULL;
QueueHandle_t publish_queue = NULL;

void beep_task(void *arg)
{
    gpio_config_t beep_cfg = {
        .pin_bit_mask = 1ULL << BEEP_GPIO,
        .intr_type = GPIO_INTR_DISABLE,
        .mode = GPIO_MODE_OUTPUT,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en = GPIO_PULLUP_DISABLE,
    };
    gpio_config(&beep_cfg);
    gpio_set_level(BEEP_GPIO, 0);

    beep_msg_t beep_msg = beep_none;
    while (1)
    {
        if (xQueueReceive(beep_queue, &beep_msg, portMAX_DELAY) == pdTRUE)
        {
            if (g_beep_status)
            {
                switch (beep_msg)
                {
                case beep_none:
                    gpio_set_level(BEEP_GPIO, 0);
                    break;
                case beep_button:
                    gpio_set_level(BEEP_GPIO, 1);
                    vTaskDelay(pdMS_TO_TICKS(100));
                    gpio_set_level(BEEP_GPIO, 0);
                    break;
                case beep_continue:
                    gpio_set_level(BEEP_GPIO, 1);
                default:
                    break;
                }
            }
        }
    }
}

static float nvs_get_float_default(nvs_handle_t h, const char *key, float def)
{
    float v = def;
    size_t len = sizeof(v);
    esp_err_t err = nvs_get_blob(h, key, &v, &len);
    if (err != ESP_OK || len != sizeof(v))
    {
        ESP_LOGI(__func__, "nvs get float %s error, use default", key);
        return def;
    }
    ESP_LOGI(__func__, "nvs get float %s = %f", key, v);
    return v;
}

static esp_err_t check_sys_config(void)
{
    nvs_handle_t nvs_handle;
    esp_err_t ret = nvs_open(NVS_SYS_CONFIG, NVS_READONLY, &nvs_handle);

    if (ret != ESP_OK)
    {
        ESP_LOGI(__func__, "error (%s) opening NVS handle!", esp_err_to_name(ret));
        return ret;
    }

    size_t require_size = 0;

    // joy adjust offset
    joy_adjust_offset_value.left.x = nvs_get_float_default(nvs_handle, NVS_SYS_LEFT_X_OFFSET, 0.0f);
    joy_adjust_offset_value.left.y = nvs_get_float_default(nvs_handle, NVS_SYS_LEFT_Y_OFFSET, 0.0f);
    joy_adjust_offset_value.right.x = nvs_get_float_default(nvs_handle, NVS_SYS_RIGHT_X_OFFSET, 0.0f);
    joy_adjust_offset_value.right.y = nvs_get_float_default(nvs_handle, NVS_SYS_RIGHT_Y_OFFSET, 0.0f);

    // ssid
    ret = nvs_get_str(nvs_handle, NVS_SYS_WIFI_SSID, NULL, &require_size);
    if (ret != ESP_OK)
    {
        ESP_LOGI(__func__, "read ssid nvs fail");
        goto check_sys_finally;
    }
    else
    {
        if (require_size == 0)
        {
            ESP_LOGI(__func__, "no wifi ssid");
            ret = ESP_FAIL;
            goto check_sys_finally;
        }
        else
        {
            nvs_get_str(nvs_handle, NVS_SYS_WIFI_SSID, g_dev_config.dev_ssid, &require_size);
        }
    }

    // pswd
    ret = nvs_get_str(nvs_handle, NVS_SYS_WIFI_PSWD, NULL, &require_size);
    if (ret != ESP_OK)
    {
        ESP_LOGI(__func__, "read pswd nvs fail");
        goto check_sys_finally;
    }
    else
    {
        if (require_size == 0)
        {
            ESP_LOGI(__func__, "no wifi pswd");
            ret = ESP_FAIL;
            goto check_sys_finally;
        }
        else
        {
            nvs_get_str(nvs_handle, NVS_SYS_WIFI_PSWD, g_dev_config.dev_pswd, &require_size);
        }
    }

    // name
    ret = nvs_get_str(nvs_handle, NVS_SYS_DEV_NAME, NULL, &require_size);
    if (ret != ESP_OK)
    {
        ESP_LOGI(__func__, "read name nvs fail");
        goto check_sys_finally;
    }
    else
    {
        if (require_size == 0)
        {
            ESP_LOGI(__func__, "no dev name");
            ret = ESP_FAIL;
            goto check_sys_finally;
        }
        else
        {
            nvs_get_str(nvs_handle, NVS_SYS_DEV_NAME, g_dev_config.dev_name, &require_size);
        }
    }

check_sys_finally:
    nvs_close(nvs_handle);
    return ret;
}

void save_wifi_config()
{
    nvs_handle_t nvs_handle;
    esp_err_t ret = nvs_open(NVS_SYS_CONFIG, NVS_READWRITE, &nvs_handle);
    if (ret != ESP_OK)
    {
        ESP_LOGI(__func__, "open nvs error, %s", esp_err_to_name(ret));
    }

    ret = nvs_set_str(nvs_handle, NVS_SYS_WIFI_SSID, g_dev_config.dev_ssid);
    if (ret != ESP_OK)
    {
        ESP_LOGI(__func__, "open nvs error, %s", esp_err_to_name(ret));
    }
    ret = nvs_set_str(nvs_handle, NVS_SYS_WIFI_PSWD, g_dev_config.dev_pswd);
    if (ret != ESP_OK)
    {
        ESP_LOGI(__func__, "open nvs error, %s", esp_err_to_name(ret));
    }
    ret = nvs_set_str(nvs_handle, NVS_SYS_DEV_NAME, g_dev_config.dev_name);
    if (ret != ESP_OK)
    {
        ESP_LOGI(__func__, "open nvs error, %s", esp_err_to_name(ret));
    }

    nvs_commit(nvs_handle);
    nvs_close(nvs_handle);
}

static void wifi_event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
    // ESP_LOGI(__func__, "event id: %d", event_id);
    if (event_id == WIFI_EVENT_AP_STACONNECTED)
    {
        wifi_event_ap_staconnected_t *event = (wifi_event_ap_staconnected_t *)event_data;
        ESP_LOGI(__func__, "station " MACSTR " join, AID=%d", MAC2STR(event->mac), event->aid);
        // AP_STA_CONNECTED
    }
    else if (event_id == WIFI_EVENT_AP_STADISCONNECTED)
    {
        wifi_event_ap_stadisconnected_t *event = (wifi_event_ap_stadisconnected_t *)event_data;
        ESP_LOGI(__func__, "station " MACSTR " leave, AID=%d", MAC2STR(event->mac), event->aid);
        // AP_STA_DISCONNECTED
    }
    else if (event_id == WIFI_EVENT_STA_DISCONNECTED)
    {
        g_wifi_con_status = 6;
        g_wifi_connected = false;
        ESP_LOGI(__func__, "Wi-Fi disconnected, trying to reconnect...");
        esp_wifi_connect();
        // STA_DISCONNECTED
    }
}

static void on_got_ip(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
    wifi_mode_t md;
    ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
    ESP_LOGI(__func__, "Got IPv4 event: Interface \"%s\" address: " IPSTR, esp_netif_get_desc(event->esp_netif), IP2STR(&event->ip_info.ip));

    esp_wifi_get_mode(&md);

    g_wifi_con_status = 3;
    g_wifi_connected = true;
    if (md == WIFI_MODE_APSTA)
    {
        save_wifi_config();
        esp_timer_start_once(g_reset_timer, 5000000);
    }
}

static void web_connect_wifi(void)
{
    g_wifi_con_status = 7;

    esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &on_got_ip, NULL);
    esp_wifi_set_storage(WIFI_STORAGE_RAM);
    wifi_config_t wifi_config = {
        .sta = {
            .threshold.authmode = WIFI_AUTH_OPEN,
        },
    };

    snprintf((char *)wifi_config.sta.ssid, sizeof(wifi_config.sta.ssid), "%s", g_dev_config.dev_ssid);
    snprintf((char *)wifi_config.sta.password, sizeof(wifi_config.sta.password), "%s", g_dev_config.dev_pswd);

    ESP_LOGI(__func__, "web sta try to connecting to %s~~~", wifi_config.sta.ssid);
    esp_wifi_set_config(WIFI_IF_STA, &wifi_config);
    esp_wifi_connect();
}

static void dev_connect_wifi(void)
{
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t wifi_init_config = WIFI_INIT_CONFIG_DEFAULT();
    esp_wifi_init(&wifi_init_config);

    esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED, &wifi_event_handler, NULL);
    esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &on_got_ip, NULL);

    wifi_config_t wifi_config = {
        .sta = {
            .threshold = {
                .authmode = WIFI_AUTH_OPEN,
            },
        },
    };

    snprintf((char *)wifi_config.sta.ssid, sizeof(wifi_config.sta.ssid), "%s", g_dev_config.dev_ssid);
    snprintf((char *)wifi_config.sta.password, sizeof(wifi_config.sta.password), "%s", g_dev_config.dev_pswd);
    ESP_LOGI(__func__, "wifi cfg: ssid: %s, pswd: %s", g_dev_config.dev_ssid, g_dev_config.dev_pswd);

    esp_wifi_set_mode(WIFI_MODE_STA);
    esp_wifi_set_config(WIFI_IF_STA, &wifi_config);
    esp_wifi_start();
    esp_wifi_connect();

    uint8_t eth_mac[6] = {0};
    esp_wifi_get_mac(WIFI_IF_STA, eth_mac);
    sprintf(g_dev_config.dev_mac, "%02X%02X%02X%02X%02X%02X", eth_mac[0], eth_mac[1], eth_mac[2], eth_mac[3], eth_mac[4], eth_mac[5]);
    ESP_LOGI(__func__, "sta mac: %s", g_dev_config.dev_mac);
}

static void start_softap(void)
{
    esp_netif_create_default_wifi_ap();
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t config = WIFI_INIT_CONFIG_DEFAULT();
    esp_wifi_init(&config);
    esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL);

    wifi_config_t wifi_config = {
        .ap = {
            .ssid = SOFT_AP_SSID,
            .ssid_len = strlen(SOFT_AP_SSID),
            .channel = 7,
            .password = SOFT_AP_PSWD,
            .max_connection = 2,
            .authmode = WIFI_AUTH_WPA_PSK,
        },
    };

    esp_wifi_set_mode(WIFI_MODE_APSTA);
    esp_wifi_set_config(WIFI_IF_AP, &wifi_config);
    esp_wifi_start();

    uint8_t eth_mac[6];
    esp_wifi_get_mac(ESP_IF_WIFI_STA, eth_mac);
    sprintf(g_dev_config.dev_mac, "%02X%02X%02X%02X%02X%02X", eth_mac[0], eth_mac[1], eth_mac[2], eth_mac[3], eth_mac[4], eth_mac[5]);

    ESP_LOGI(__func__, "DEV STA STATION MAC : %s", g_dev_config.dev_mac);
}

static char *scan_wifi_ssid()
{
    uint16_t number = 10;
    uint16_t ap_count = 0;
    wifi_ap_record_t *ap_info = (wifi_ap_record_t *)user_malloc(10 * sizeof(wifi_ap_record_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);

    if (ap_info == NULL)
    {
        ESP_LOGE(__func__, "ap_info allocate memory fail");
        return NULL;
    }
    memset(ap_info, 0, 10 * sizeof(wifi_ap_record_t));
    esp_wifi_scan_start(NULL, true);

    esp_wifi_scan_get_ap_num(&ap_count);
    ESP_LOGI(__func__, "Total Aps number: %u", ap_count);
    esp_wifi_scan_get_ap_records(&number, ap_info);

    cJSON *wifi_array = cJSON_CreateArray();

    for (int i = 0; (i < 10) && (i < ap_count); i++)
    {
        cJSON *item = cJSON_CreateObject();
        cJSON_AddStringToObject(item, "ssid", (const char *)ap_info[i].ssid);
        cJSON_AddNumberToObject(item, "rssi", ap_info[i].rssi);
        cJSON_AddItemToArray(wifi_array, item);
    }

    char *data = cJSON_PrintUnformatted(wifi_array);

    cJSON_Delete(wifi_array);
    user_free(__func__, ap_info);
    return data;
}

static esp_err_t root_uri_handler(httpd_req_t *req)
{
    ESP_LOGI(__func__, "Server root");
    httpd_resp_set_type(req, "text/html");
    httpd_resp_send(req, root_start, root_end - root_start);
    return ESP_OK;
}

static esp_err_t scan_uri_handler(httpd_req_t *req)
{
    char *body = scan_wifi_ssid();
    httpd_resp_set_type(req, "application/json");
    if (body == NULL)
    {
        ESP_LOGE(__func__, "no ap wifi");
        httpd_resp_send(req, "[]", HTTPD_RESP_USE_STRLEN);
        return ESP_OK;
    }
    ESP_LOGI(__func__, "ap list: %s", body);
    httpd_resp_send(req, body, HTTPD_RESP_USE_STRLEN);
    user_free(__func__, body);
    return ESP_OK;
}

static esp_err_t config_uri_handler(httpd_req_t *req)
{
    char *body = user_malloc(128, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (body == NULL)
    {
        ESP_LOGI(__func__, "Failed to allocate memory for request body");
        httpd_resp_set_type(req, "application/json");
        httpd_resp_send(req, "{\"code\": \"400\"}", HTTPD_RESP_USE_STRLEN);
        return ESP_FAIL;
    }

    char *p;
    memset(body, 0x00, 128);

    int len = httpd_req_recv(req, body, 127);
    if (len <= 0)
    {
        ESP_LOGI(__func__, "Failed to recvive request body");
        user_free(__func__, body);
        httpd_resp_set_type(req, "application/json");
        httpd_resp_send(req, "{\"code\": \"400\"}", HTTPD_RESP_USE_STRLEN);
        return ESP_FAIL;
    }

    ESP_LOGI(__func__, "Received request body: %s", body);

    cJSON *root = cJSON_Parse(body);
    user_free(__func__, body);
    if (root == NULL)
    {
        ESP_LOGI(__func__, "Wifi config body error");
        httpd_resp_set_type(req, "application/json");
        httpd_resp_send(req, "{\"code\": \"400\"}", HTTPD_RESP_USE_STRLEN);
        return ESP_FAIL;
    }
    memset(g_dev_config.dev_ssid, 0x00, sizeof(g_dev_config.dev_ssid));
    memset(g_dev_config.dev_pswd, 0x00, sizeof(g_dev_config.dev_pswd));
    memset(g_dev_config.dev_name, 0x00, sizeof(g_dev_config.dev_name));

    p = cJSON_GetObjectItem(root, "ssid") ? cJSON_GetObjectItem(root, "ssid")->valuestring : "";
    snprintf(g_dev_config.dev_ssid, sizeof(g_dev_config.dev_ssid), "%s", p);
    p = cJSON_GetObjectItem(root, "pswd") ? cJSON_GetObjectItem(root, "pswd")->valuestring : "";
    snprintf(g_dev_config.dev_pswd, sizeof(g_dev_config.dev_pswd), "%s", p);
    p = cJSON_GetObjectItem(root, "name") ? cJSON_GetObjectItem(root, "name")->valuestring : "";
    snprintf(g_dev_config.dev_name, sizeof(g_dev_config.dev_name), "%s", p);

    ESP_LOGI(__func__, "ssid: %s, pswd: %s, name: %s", g_dev_config.dev_ssid, g_dev_config.dev_pswd, g_dev_config.dev_name);

    cJSON_Delete(root);

    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, "{\"code\":\"200\"}", HTTPD_RESP_USE_STRLEN);
    web_connect_wifi();

    return ESP_OK;
}

static esp_err_t status_uri_handler(httpd_req_t *req)
{
    ESP_LOGI(__func__, "status_uri");
    char buf[2] = {0};
    itoa(g_wifi_con_status, buf, 10);

    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, buf, strlen(buf));

    return ESP_OK;
}

static esp_err_t generate_204_handler(httpd_req_t *req)
{
    ESP_LOGI(__func__, "generate_204");
    httpd_resp_set_status(req, "303 See Other");
    httpd_resp_set_hdr(req, "Location", dev_host_web);
    httpd_resp_send(req, "", 0);
    return ESP_OK;
}

static esp_err_t http_404_error_handler(httpd_req_t *req, httpd_err_code_t err)
{
    ESP_LOGI(__func__, "http_404_error");
    httpd_resp_set_status(req, "303 See Other");
    httpd_resp_set_hdr(req, "Location", dev_host_web);
    httpd_resp_send(req, "", 0);
    return ESP_OK;
}

static httpd_handle_t start_web_server(void)
{
    ESP_LOGI(__func__, "start web server");
    httpd_handle_t server = NULL;
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();

    httpd_uri_t root_uri = {
        .uri = "/",
        .method = HTTP_GET,
        .handler = root_uri_handler,
        .user_ctx = NULL,
    };
    httpd_uri_t scan_uri = {
        .uri = "/scanap",
        .method = HTTP_GET,
        .handler = scan_uri_handler,
        .user_ctx = NULL,
    };
    httpd_uri_t config_uri = {
        .uri = "/config",
        .method = HTTP_POST,
        .handler = config_uri_handler,
        .user_ctx = NULL,
    };
    httpd_uri_t status_uri = {
        .uri = "/status",
        .method = HTTP_GET,
        .handler = status_uri_handler,
        .user_ctx = NULL,
    };
    httpd_uri_t generate_204_uri = {
        .uri = "/generate_204",
        .method = HTTP_GET,
        .handler = generate_204_handler,
        .user_ctx = NULL,
    };

    ESP_LOGI(__func__, "server port: %d", config.server_port);
    if (httpd_start(&server, &config) == ESP_OK)
    {
        ESP_LOGI(__func__, "Register URI handlers");
        httpd_register_uri_handler(server, &root_uri);
        httpd_register_uri_handler(server, &scan_uri);
        httpd_register_uri_handler(server, &status_uri);
        httpd_register_uri_handler(server, &config_uri);
        httpd_register_uri_handler(server, &generate_204_uri);
        httpd_register_err_handler(server, HTTPD_404_NOT_FOUND, http_404_error_handler);
    }

    return server;
}

void mqtt_event_process(const char *data)
{
    cJSON *root = cJSON_Parse(data);
    if (root != NULL)
    {
        cJSON *tmp_json = cJSON_GetObjectItem(root, "code");
        if (tmp_json == NULL)
        {
            ESP_LOGE(__func__, "mqtt data code is NULL");
        }
        else
        {
            int code = tmp_json->valueint;
            ESP_LOGI(__func__, "mqtt code: %d", code);
            /* 600(OTA): {"code":600,"url":"https://..."} 后台固件升级 */
            if (code == 600)
            {
                cJSON *url_json = cJSON_GetObjectItem(root, "url");
                if (url_json != NULL && url_json->valuestring != NULL && url_json->valuestring[0] != '\0')
                {
                    ESP_LOGI(__func__, "OTA cmd, url: %s", url_json->valuestring);
                    ota_start_async(url_json->valuestring);
                }
                else
                {
                    ESP_LOGE(__func__, "ota url invalid");
                }
            }

            /* 800(绑定同步): 车端或其他入口发起的绑定/解绑通知（原 600，为 OTA 让位） */
            if (code == 800)
            {
                cJSON *data_json = cJSON_GetObjectItem(root, "data");
                cJSON *bind_json = cJSON_GetObjectItem(data_json, "bind");
                cJSON *mac_json = cJSON_GetObjectItem(data_json, "mac");

                if (cJSON_IsBool(bind_json))
                {
                    bool bind = cJSON_IsTrue(bind_json);
                    const char *mac = (mac_json != NULL && mac_json->valuestring != NULL) ? mac_json->valuestring : "";
                    ESP_LOGI(__func__, "bind sync: %s remote[%s]", bind ? "BIND" : "UNBIND", mac);

                    if (bind)
                    {
                        snprintf(g_bind_remote_dev.remote, sizeof(g_bind_remote_dev.remote), "%s", mac);
                        g_bind_remote_dev.is_bind = true;
                        espnow_init(g_bind_remote_dev.remote, ESPNOW_ROLE_INITIATOR, NULL);
                        /* STUN P2P: 登记新对端并发起首次交换 */
                        stun_set_role(true);
                        stun_set_peer_mac(g_bind_remote_dev.remote);
                        stun_post_cmd(STUN_CMD_QUERY_REPORT, 0, 0, stun_report_mapping, NULL);
                    }
                    else
                    {
                        g_bind_remote_dev.is_bind = false;
                        memset(g_bind_remote_dev.remote, 0x00, sizeof(g_bind_remote_dev.remote));
                        espnow_soft_stop();
                        stun_p2p_stop();
                    }
                }
                else
                {
                    ESP_LOGE(__func__, "bind sync field invalid");
                }
            }

            /* 700(STUN P2P 地址交换, 双向统一): 对端经 MQTT 发来它的公网映射,
             * 收到即启动打洞 (处理函数在 bsp_display.c) */
            if (code == 700)
            {
                cJSON *data_json = cJSON_GetObjectItem(root, "data");
                cJSON *ip_json = cJSON_GetObjectItem(data_json, "ip");
                cJSON *port_json = cJSON_GetObjectItem(data_json, "port");

                if (ip_json != NULL && port_json != NULL)
                {
                    stun_handle_peer_response((uint32_t)ip_json->valuedouble, (uint16_t)port_json->valueint);
                }
                else
                {
                    ESP_LOGE(__func__, "stun peer resp field invalid");
                }
            }

            switch (code)
            {
            case 200:
                break;
            case 300:
                break;
            default:
                break;
            }
        }
        cJSON_Delete(root);
    }
}

static void log_error_if_nonzero(const char *message, int error_code)
{
    if (error_code != 0)
    {
        ESP_LOGE(__func__, "Last error %s: 0x%x", message, error_code);
    }
}

static void mqtt_event_handler(void *handler_args, esp_event_base_t base, int32_t event_id, void *event_data)
{
    ESP_LOGD(__func__, "Event dispatched from event loop base=%s, event_id=%" PRIi32, base, event_id);
    esp_mqtt_event_handle_t event = event_data;

    ESP_LOGD(__func__, "free heap size is %" PRIu32 ", minimum %" PRIu32, esp_get_free_heap_size(), esp_get_minimum_free_heap_size());

    switch ((esp_mqtt_event_id_t)event_id)
    {
    case MQTT_EVENT_CONNECTED:
    {
        char mqtt_topic_cloud[64] = {0};
        snprintf(mqtt_topic_cloud, sizeof(mqtt_topic_cloud), "%s/%s/user/get", g_dev_mqtt.ProductKey, g_dev_mqtt.DeviceName);
        ESP_LOGI(__func__, "topic is %s", mqtt_topic_cloud);

        esp_mqtt_client_subscribe(g_mqtt_client, mqtt_topic_cloud, 1);

        /* STUN P2P 首次交换在 MQTT 连接建立后才发起:
         * 700 报文经云端转发, 若在连接前发布会被丢弃且无自愈路径 */
        if (g_bind_remote_dev.is_bind)
        {
            static bool s_stun_started = false; /* MQTT 可能断连重连, 只发起一次 */
            if (!s_stun_started)
            {
                s_stun_started = true;
                stun_set_role(true); /* initiator: 断链后主动重试交换 */
                stun_post_cmd(STUN_CMD_QUERY_REPORT, 0, 0, stun_report_mapping, NULL);
            }
        }
    }
    break;

    case MQTT_EVENT_DISCONNECTED:
    {
        ESP_LOGI(__func__, "MQTT_EVENT_DISCONNECTED");
    }
    break;

    case MQTT_EVENT_SUBSCRIBED:
    {
        ESP_LOGI(__func__, "MQTT_EVENT_SUBSCRIBED, msg_id=%d", event->msg_id);
    }
    break;

    case MQTT_EVENT_DATA:
    {
        ESP_LOGI(__func__, "TOPIC=%.*s", event->topic_len, event->topic);
        ESP_LOGI(__func__, "DATA=%.*s", event->data_len, event->data);
        mqtt_event_process((const char *)(event->data));
    }
    break;

    case MQTT_EVENT_ERROR:
    {
        if (event->error_handle->error_type == MQTT_ERROR_TYPE_TCP_TRANSPORT)
        {
            log_error_if_nonzero("reported from esp-tls", event->error_handle->esp_tls_last_esp_err);
            log_error_if_nonzero("reported from tls stack", event->error_handle->esp_tls_stack_err);
            log_error_if_nonzero("captured as transport's socket errno", event->error_handle->esp_transport_sock_errno);
            ESP_LOGI(__func__, "Last errno string (%s)", strerror(event->error_handle->esp_transport_sock_errno));
        }
    }
    break;

    default:
    {
        ESP_LOGI(__func__, "Other event id:%d", event->event_id);
    }
    break;
    }
}

static void start_mqtt_app(void)
{
    iotx_dev_meta_info_t *meta_info = user_malloc(sizeof(iotx_dev_meta_info_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    memset(meta_info, 0x00, sizeof(iotx_dev_meta_info_t));
    memcpy(meta_info->product_key, g_dev_mqtt.ProductKey, strlen(g_dev_mqtt.ProductKey));
    memcpy(meta_info->device_name, g_dev_mqtt.DeviceName, strlen(g_dev_mqtt.DeviceName));
    memcpy(meta_info->device_secret, g_dev_mqtt.DeviceSecret, strlen(g_dev_mqtt.DeviceSecret));

    iotx_sign_mqtt_t *sign_mqtt = user_malloc(sizeof(iotx_sign_mqtt_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    memset(sign_mqtt, 0x00, sizeof(iotx_sign_mqtt_t));

    IOT_Sign_MQTT(IOTX_CLOUD_REGION_SHANGHAI, meta_info, sign_mqtt);

    // ESP_LOGI(__func__, "pswd: %s %s %s %s", sign_mqtt->password, sign_mqtt->clientid, sign_mqtt->username, sign_mqtt->clientid);

    esp_mqtt_client_config_t *mqtt_cfg = user_malloc(sizeof(esp_mqtt_client_config_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    memset(mqtt_cfg, 0, sizeof(esp_mqtt_client_config_t));

    mqtt_cfg->broker.address.hostname = sign_mqtt->hostname;
    mqtt_cfg->broker.address.port = sign_mqtt->port;
    mqtt_cfg->broker.address.transport = MQTT_TRANSPORT_OVER_TCP;
    mqtt_cfg->network.disable_auto_reconnect = false;
    mqtt_cfg->credentials.username = sign_mqtt->username;
    mqtt_cfg->credentials.client_id = sign_mqtt->clientid;
    mqtt_cfg->credentials.authentication.password = sign_mqtt->password;
    mqtt_cfg->session.keepalive = 120;
    mqtt_cfg->session.disable_clean_session = true;
    mqtt_cfg->session.protocol_ver = MQTT_PROTOCOL_V_5;
    mqtt_cfg->session.message_retransmit_timeout = 3000;

    g_mqtt_client = esp_mqtt_client_init(mqtt_cfg);

    // 事件处理函数
    esp_mqtt_client_register_event(g_mqtt_client, ESP_EVENT_ANY_ID, mqtt_event_handler, NULL);
    esp_mqtt_client_start(g_mqtt_client);
}

static void get_device_info()
{
    char *resp = user_malloc(256, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    const char *url = HTTPS_HOST "/register_device";
    cJSON *root = cJSON_CreateObject();
    cJSON_AddNumberToObject(root, "type", 1);
    cJSON_AddStringToObject(root, "mac", g_dev_config.dev_mac);
    cJSON_AddStringToObject(root, "name", g_dev_config.dev_name);
    char *body = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);

    esp_err_t ret = ESP_OK;
    int retry = 0;

try_get_dev_info:
    memset(resp, 0x00, 256);

    ret = http_post(url, body, resp, 256);

    if (retry > 12)
    {
        ESP_LOGE(__func__, "device info get retry exceeded, restarting");
        esp_restart();
    }

    if (ret != ESP_OK)
    {
        retry++;
        ESP_LOGE(__func__, "device info get err! retry times: %d", retry);
        vTaskDelay(pdMS_TO_TICKS(5000));
        goto try_get_dev_info;
    }
    else
    {
        ESP_LOGI(__func__, "resp: %s", resp);
        root = cJSON_Parse(resp);
        if (root == NULL)
        {
            retry++;
            ESP_LOGE(__func__, "resp parse to json fail! retry times: %d", retry);
            vTaskDelay(pdMS_TO_TICKS(5000));
            goto try_get_dev_info;
        }
        else
        {
            bool success = cJSON_IsTrue(cJSON_GetObjectItem(root, "success"));
            if (success)
            {
                cJSON *data = cJSON_GetObjectItem(root, "data");
                char *product_key = (cJSON_GetObjectItem(data, "ProductKey") != NULL ? cJSON_GetObjectItem(data, "ProductKey")->valuestring : NULL);
                char *device_name = (cJSON_GetObjectItem(data, "DeviceName") != NULL ? cJSON_GetObjectItem(data, "DeviceName")->valuestring : NULL);
                char *device_secret = (cJSON_GetObjectItem(data, "DeviceSecret") != NULL ? cJSON_GetObjectItem(data, "DeviceSecret")->valuestring : NULL);
                if (product_key == NULL || device_name == NULL || device_secret == NULL)
                {
                    retry++;
                    cJSON_Delete(root);
                    ESP_LOGE(__func__, "mqtt triplet get fail! retry times: %d", retry);
                    vTaskDelay(pdMS_TO_TICKS(5000));
                    goto try_get_dev_info;
                }

                memset(g_dev_mqtt.ProductKey, 0x00, sizeof(g_dev_mqtt.ProductKey));
                memset(g_dev_mqtt.DeviceName, 0x00, sizeof(g_dev_mqtt.DeviceName));
                memset(g_dev_mqtt.DeviceSecret, 0x00, sizeof(g_dev_mqtt.DeviceSecret));

                snprintf(g_dev_mqtt.ProductKey, sizeof(g_dev_mqtt.ProductKey), "%s", product_key);
                snprintf(g_dev_mqtt.DeviceName, sizeof(g_dev_mqtt.DeviceName), "%s", device_name);
                snprintf(g_dev_mqtt.DeviceSecret, sizeof(g_dev_mqtt.DeviceSecret), "%s", device_secret);
            }
            cJSON_Delete(root);
        }
    }
    ESP_LOGI(__func__, "dev_info: %s, %s, %s", g_dev_mqtt.ProductKey, g_dev_mqtt.DeviceName, g_dev_mqtt.DeviceSecret);
    user_free(__func__, resp);
    user_free(__func__, body);
}

static void get_bind_dev()
{
    char *resp = user_malloc(256, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    const char *url = HTTPS_HOST "/get_binddev";
    cJSON *root = cJSON_CreateObject();
    cJSON_AddNumberToObject(root, "type", 1);   // 1: 遥控器 2: 车
    cJSON_AddStringToObject(root, "mac", g_dev_config.dev_mac);
    cJSON_AddStringToObject(root, "name", g_dev_config.dev_name);
    char *body = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);

    esp_err_t ret = ESP_OK;
    int retry = 0;

try_get_bind_dev:
    memset(resp, 0x00, 256);

    ret = http_post(url, body, resp, 256);

    if (retry > 12)
    {
        ESP_LOGE(__func__, "get bind dev retry exceeded, restarting");
        esp_restart();
    }

    if (ret != ESP_OK)
    {
        retry++;
        ESP_LOGE(__func__, "device info get err! retry times: %d", retry);
        vTaskDelay(pdMS_TO_TICKS(5000));
        goto try_get_bind_dev;
    }
    else
    {
        root = cJSON_Parse(resp);
        if (root == NULL)
        {
            retry++;
            ESP_LOGE(__func__, "resp parse to json fail! retry times: %d", retry);
            vTaskDelay(pdMS_TO_TICKS(5000));
            goto try_get_bind_dev;
        }
        else
        {
            bool success = cJSON_IsTrue(cJSON_GetObjectItem(root, "success"));
            if (success)
            {
                cJSON *remote = cJSON_GetObjectItem(root, "remote");
                if (remote != NULL && remote->valuestring != NULL && remote->valuestring[0] != '\0')
                {
                    g_bind_remote_dev.is_bind = true;
                    snprintf(g_bind_remote_dev.remote, sizeof(g_bind_remote_dev.remote), "%s", remote->valuestring);
                }
                else
                {
                    g_bind_remote_dev.is_bind = false;
                }
            }
            else
            {
                g_bind_remote_dev.is_bind = false;
                memset(g_bind_remote_dev.remote, 0x00, sizeof(g_bind_remote_dev.remote));
            }
            cJSON_Delete(root);
        }
    }

    ESP_LOGI(__func__, "remote %s bind dev[%s]", g_bind_remote_dev.is_bind ? "is" : "is not", g_bind_remote_dev.is_bind ? g_bind_remote_dev.remote : "NULL");
    user_free(__func__, resp);
    user_free(__func__, body);
}

void reset_timer_callback(void *arg)
{
    if (g_mqtt_client != NULL)
    {
        esp_mqtt_client_stop(g_mqtt_client);
    }
    ESP_LOGI(__func__, "dev will restart");
    esp_restart();
}

/* 注意: 云端 MQTT 为所有设备共享约 5 条/秒的总量限制, 该通道仅作最终兜底,
 * 正常情况下控制流走 ESP-NOW / STUN P2P, 不会触碰此配额 */
void mqtt_publish_task(void *arg)
{
    while (1)
    {

        mqtt_message_t msg = {0};
        if (xQueueReceive(publish_queue, &msg, portMAX_DELAY) == pdTRUE)
        {
            if (msg.data != NULL)
            {
                char joycon_topic[128] = {0};
                snprintf(joycon_topic, sizeof(joycon_topic), "/%s/%s/user/joycon", g_dev_mqtt.ProductKey, g_dev_mqtt.DeviceName);
                esp_mqtt_client_publish(g_mqtt_client, joycon_topic, msg.data, 0, 1, 0);

                if (msg.dynamic)
                {
                    user_free(__func__, msg.data);
                }
            }
        }
    }
}

void app_main(void)
{
    ESP_LOGI("FW", "Version: %s", Version);
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    esp_netif_init();
    esp_event_loop_create_default();

    esp_timer_create_args_t esp_timer_args = {
        .callback = reset_timer_callback,
    };
    esp_timer_create(&esp_timer_args, &g_reset_timer);

    beep_queue = xQueueCreate(5, sizeof(beep_msg_t));
    publish_queue = xQueueCreate(10, sizeof(mqtt_message_t));

    xTaskCreatePinnedToCore(beep_task, "beep_task", 1024 * 4, NULL, 6, NULL, 0);
    xTaskCreatePinnedToCore(button_task, "button_task", 1024 * 4, NULL, 10, NULL, 0);
    xTaskCreatePinnedToCore(joystick_task, "joystick_task", 1024 * 4, NULL, 5, NULL, 0);
    xTaskCreatePinnedToCore(mqtt_publish_task, "mqtt_publish_task", 1024 * 4, NULL, 4, NULL, 0);
    xTaskCreatePinnedToCore(display_task, "display_task", 1024 * 8, NULL, 5, NULL, 1);

    ret = check_sys_config();
    if (ret == ESP_OK)
    {
        dev_connect_wifi();
        while (!g_wifi_connected)
        {
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
        get_device_info();
        get_bind_dev();
        start_mqtt_app();

        /* ESP-NOW 直连链路: remote 即对端 MAC, 探测成功后自动切换本地链路,
         * 失败或格式非 MAC 时保持 MQTT 云端链路 */
        if (g_bind_remote_dev.is_bind)
        {
            espnow_init(g_bind_remote_dev.remote, ESPNOW_ROLE_INITIATOR, NULL);
            /* STUN P2P 登记对端 MAC (心跳身份校验);
             * 首次交换等 MQTT_EVENT_CONNECTED 后发起 (见 mqtt_event_handler) */
            stun_set_peer_mac(g_bind_remote_dev.remote);
        }
    }
    else
    {
        start_softap();
        start_web_server();
        dns_server_config_t config = DNS_SERVER_CONFIG_SINGLE("*" /* all A queries */, "WIFI_AP_DEF" /* softAP netif ID */);
        start_dns_server(&config);
    }

    while (1)
    {
        esp_wifi_sta_get_rssi(&g_wifi_rssi);
        vTaskDelay(pdMS_TO_TICKS(1000));
        ESP_LOGI(__func__, "hello world, rssi = %d", g_wifi_rssi);
    }
}
