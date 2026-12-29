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
#include "driver/gpio.h"
#include "cJSON.h"

#include "bsp_dns.h"
#include "bsp_http.h"
#include "bsp_config.h"
#include "bsp_motor.h"
#include "bsp_servo.h"
#include "bsp_light.h"
#include "bsp_espnow.h"
#include "bsp_stun.h"
#include "bsp_ota.h"
#include "sign_api.h"

/* 前向声明: mqtt_joycon_process(800/700 分支)与 app_main 在定义之前引用 */
void mqtt_event_process(const char *data);

bool g_wifi_connected = false;
int g_wifi_con_status = 0;
int g_wifi_rssi = 0;
dev_config_t g_dev_config = {0};
bind_remote_dev_t g_bind_remote_dev = {.remote = {0}, .is_bind = false};

dev_mqtt_t g_dev_mqtt = {0};
esp_mqtt_client_handle_t g_mqtt_client = NULL;
esp_timer_handle_t g_reset_timer = NULL;
esp_timer_handle_t g_cmd_watchdog_timer = NULL;

/* 失控保护: 3s 内未收到手柄指令自动停车 */
#define CMD_WATCHDOG_TIMEOUT_US (3 * 1000000ULL)

/* 双摇杆参数 */
#define JOY_FULL_SCALE 255   /* 摇杆满量程 */
#define JOY_DEADZONE    10   /* 摇杆回中死区, 消除抖动 */

/* BOOT0(GPIO0) 长按恢复出厂: 低电平有效, 内部上拉, 按住 3s 触发 */
#define BOOT0_GPIO               GPIO_NUM_0
#define BOOT0_ACTIVE_LEVEL       0
#define BOOT0_HOLD_TIME_MS       3000
#define BOOT0_DEBOUNCE_MS        50   /* 采样周期兼作消抖 */
#define BOOT0_TASK_STACK         2048

static void car_safe_stop(void)
{
    car_stop();
    bsp_servo_set_angle(STEER_CENTER_ANGLE); /* 舵机回中 */

    /* 车已停, 看门狗无需再触发 */
    if (g_cmd_watchdog_timer != NULL)
    {
        esp_timer_stop(g_cmd_watchdog_timer);
    }
}

static void cmd_watchdog_callback(void *arg)
{
    ESP_LOGW(__func__, "no ctrl cmd in 3s, auto stop car");
    car_safe_stop();
}

static void cmd_watchdog_feed(void)
{
    if (g_cmd_watchdog_timer == NULL)
    {
        return;
    }

    /* 注意: esp_timer_start_once 对已 armed 的定时器会返回 ESP_ERR_INVALID_STATE,
     * 且不会重置倒计时! 必须用 esp_timer_restart 才能重新计时 */
    if (esp_timer_is_active(g_cmd_watchdog_timer))
    {
        esp_timer_restart(g_cmd_watchdog_timer, CMD_WATCHDOG_TIMEOUT_US);
    }
    else
    {
        esp_timer_start_once(g_cmd_watchdog_timer, CMD_WATCHDOG_TIMEOUT_US);
    }
}

static void check_factory_reset(void)
{
    gpio_config_t boot0_config = {
        .pin_bit_mask = 1ULL << BOOT0_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&boot0_config));
}

/* 恢复出厂前善后: 停车 + 回舵 + 关灯 + 断开 MQTT, 再擦除 NVS 重启 */
static void factory_reset(void)
{
    ESP_LOGW(__func__, "BOOT0 held %d ms, factory reset!", BOOT0_HOLD_TIME_MS);

    /* 安全停车, 防止擦写期间小车失控 */
    car_safe_stop();
    bsp_light_set(false);

    if (g_mqtt_client != NULL)
    {
        esp_mqtt_client_stop(g_mqtt_client);
    }

    /* 断开 WiFi, 避免擦除 NVS 期间触发重连逻辑 */
    esp_wifi_stop();
    vTaskDelay(pdMS_TO_TICKS(100));

    esp_err_t ret = nvs_flash_erase();
    if (ret != ESP_OK)
    {
        ESP_LOGE(__func__, "nvs erase fail: %s", esp_err_to_name(ret));
    }
    else
    {
        ESP_LOGI(__func__, "nvs erased, will enter provision mode after restart");
    }

    esp_restart();
}

/* BOOT0 长按检测: 连续低电平达到 BOOT0_HOLD_TIME_MS 触发恢复出厂
 * 用状态机而非一次性读取: 松手或抖动会立即清零计时, 避免累计误触发 */
static void boot0_detect_task(void *arg)
{
    int held_ms = 0;

    while (1)
    {
        if (gpio_get_level(BOOT0_GPIO) == BOOT0_ACTIVE_LEVEL)
        {
            held_ms += BOOT0_DEBOUNCE_MS;
            if (held_ms >= BOOT0_HOLD_TIME_MS)
            {
                factory_reset();
            }
        }
        else
        {
            held_ms = 0;
        }

        vTaskDelay(pdMS_TO_TICKS(BOOT0_DEBOUNCE_MS));
    }
}

static void boot0_init(void)
{
    check_factory_reset();

    if (xTaskCreate(boot0_detect_task, "boot0_det", BOOT0_TASK_STACK, NULL, 5, NULL) != pdPASS)
    {
        ESP_LOGE(__func__, "boot0 detect task create fail");
    }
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
        ESP_LOGW(__func__, "Wi-Fi disconnected, stop car & trying to reconnect...");
        car_safe_stop(); /* WiFi 断开, 立即停车(失控保护) */
        esp_wifi_connect();
        // AP_STA_DISCONNECTED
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

static void mqtt_joycon_process(cJSON *root, int code)
{
    cJSON *data_json = cJSON_GetObjectItem(root, "data");

    switch (code)
    {
    case 101: /* 双摇杆控制: {"code":101,"data":{"left":{"x":,"y":},"right":{"x":,"y":}},"remote":""}
               * 左摇杆 Y 轴: 油门 -255~255 (正=前进, 负=后退), 驱动两个后轮电机
               * 右摇杆 X 轴: 转向 -255~255 (负=左转, 正=右转), 映射到舵机角度 */
    {
        /* 绑定校验: remote 字段非空时, 必须与已绑定遥控器一致才执行 */
        // cJSON *remote_json = cJSON_GetObjectItem(root, "remote");
        // if (cJSON_IsString(remote_json) && remote_json->valuestring[0] != '\0')
        // {
        //     if (!g_bind_remote_dev.is_bind || strcmp(remote_json->valuestring, g_bind_remote_dev.remote) != 0)
        //     {
        //         ESP_LOGW(__func__, "remote[%s] not bound, ignore cmd", remote_json->valuestring);
        //         break;
        //     }
        // }

        cJSON *left_y = cJSON_GetObjectItem(cJSON_GetObjectItem(data_json, "left"), "y");
        cJSON *right_x = cJSON_GetObjectItem(cJSON_GetObjectItem(data_json, "right"), "x");

        if (data_json == NULL || left_y == NULL || right_x == NULL)
        {
            ESP_LOGE(__func__, "joycon json invalid, stop car");
            car_safe_stop();
            break;
        }

        int throttle = left_y->valueint; /* 油门 */
        int steer = right_x->valueint;   /* 转向 */

        /* 摇杆回中死区, 消除中心位置抖动 */
        if (throttle > -JOY_DEADZONE && throttle < JOY_DEADZONE)
        {
            throttle = 0;
        }
        if (steer > -JOY_DEADZONE && steer < JOY_DEADZONE)
        {
            steer = 0;
        }

        ESP_LOGI(__func__, "joycon: throttle=%d, steer=%d", throttle, steer);

        /* 油门 -> 两个后轮电机同速 (bsp_motor_set 内部钳位 ±255, 换向先断 PWM) */
        bsp_motor_set(MOTOR_LEFT, throttle);
        bsp_motor_set(MOTOR_RIGHT, throttle);

        /* 转向 -255~255 -> 舵机角度 STEER_LEFT_ANGLE ~ STEER_RIGHT_ANGLE */
        int angle = STEER_CENTER_ANGLE + steer * (STEER_RIGHT_ANGLE - STEER_CENTER_ANGLE) / JOY_FULL_SCALE;
        bsp_servo_set_angle(angle);

        /* 收到有效电机指令, 喂看门狗 */
        cmd_watchdog_feed();
    }
    break;

    case 800: /* 绑定同步: {"code":800,"data":{"bind":true/false,"mac":"","name":""}}
               * 遥控器/后台经当前链路(ESP-NOW/STUN P2P/MQTT)下发,
               * 车端据此实时更新本地绑定状态, 免重启生效
               * (600 已让位给 OTA 指令, 绑定同步统一用 800, 与遥控器/后台一致) */
    {
        if (data_json == NULL)
        {
            ESP_LOGE(__func__, "bind sync json invalid");
            break;
        }

        cJSON *bind_json = cJSON_GetObjectItem(data_json, "bind");
        cJSON *mac_json = cJSON_GetObjectItem(data_json, "mac");
        cJSON *name_json = cJSON_GetObjectItem(data_json, "name");

        if (!cJSON_IsBool(bind_json))
        {
            ESP_LOGE(__func__, "bind sync field invalid");
            break;
        }

        bool bind = cJSON_IsTrue(bind_json);
        const char *mac = (mac_json != NULL && mac_json->valuestring != NULL) ? mac_json->valuestring : "";
        const char *name = (name_json != NULL && name_json->valuestring != NULL) ? name_json->valuestring : "";

        ESP_LOGI(__func__, "bind sync: %s remote[%s] mac[%s]", bind ? "BIND" : "UNBIND", name, mac);

        if (bind)
        {
            /* 绑定: 更新对端标识(遥控器 MAC)并拉起 ESP-NOW 应答链路,
             * STUN P2P 登记新对端并预持映射 (等遥控器发 700 交换) */
            snprintf(g_bind_remote_dev.remote, sizeof(g_bind_remote_dev.remote), "%s", mac);
            g_bind_remote_dev.is_bind = true;
            espnow_init(g_bind_remote_dev.remote, ESPNOW_ROLE_RESPONDER, mqtt_event_process);
            stun_set_role(false);
            stun_set_peer_mac(g_bind_remote_dev.remote);
            stun_post_cmd(STUN_CMD_PUNCH, 0, 0, NULL, mqtt_event_process);
        }
        else
        {
            /* 解绑: 安全停车, 清空绑定, 软停机 ESP-NOW 与 STUN P2P
             * (从 espnow/stun 解析回调进来时不能 deinit 删自身任务, 软停机保留任务) */
            car_safe_stop();
            g_bind_remote_dev.is_bind = false;
            memset(g_bind_remote_dev.remote, 0x00, sizeof(g_bind_remote_dev.remote));
            espnow_soft_stop();
            stun_p2p_stop();
        }
    }
    break;

    case 201: /* 灯光控制: {"code":201,"data":true/false} */
    {
        if (data_json == NULL)
        {
            ESP_LOGE(__func__, "light ctrl json invalid");
            break;
        }

        bool on = cJSON_IsTrue(data_json);
        bsp_light_set(on);
    }
    break;

    default:
        break;
    }
}

/* 700 异步处理: STUN 查询/回发/打洞均由 stun 管理任务执行, 不阻塞 MQTT 事件循环 */
static uint32_t s_stun_peer_ip = 0;    /* 网络字节序, 700 到达时暂存 */
static uint16_t s_stun_peer_port = 0;

/* 管理任务回调: 查询成功后回发 700 带自己的映射
 * remote 字段必填: 云端按该字段寻址转发到绑定对端(遥控器), 缺失则无法送达 */
static void stun_report_mapping_car(void)
{
    cJSON *resp = cJSON_CreateObject();
    cJSON_AddNumberToObject(resp, "code", 700);
    cJSON *resp_data = cJSON_CreateObject();
    cJSON_AddNumberToObject(resp_data, "ip", ntohl(g_stun_map.ip));
    cJSON_AddNumberToObject(resp_data, "port", ntohs(g_stun_map.port));
    cJSON_AddItemToObject(resp, "data", resp_data);
    cJSON_AddStringToObject(resp, "remote", g_bind_remote_dev.remote);
    char *publish = cJSON_PrintUnformatted(resp);
    cJSON_Delete(resp);

    char joycon_topic[64] = {0};
    snprintf(joycon_topic, sizeof(joycon_topic), "/%s/%s/user/joycon", g_dev_mqtt.ProductKey, g_dev_mqtt.DeviceName);
    esp_mqtt_client_publish(g_mqtt_client, joycon_topic, publish, 0, 1, 0);
    free(publish);
    ESP_LOGI(__func__, "stun mapping reported (700)");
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

            /* 700(STUN P2P 地址交换, 双向统一): 对端发来它的公网映射
             * 情形 1: P2P 未启动 → 首次交换, 异步 查询→回发700→打洞
             * 情形 2: 已运行且对端地址变化 (对端 NAT 重映射后重发的 700)
             *         → update_peer 重打洞; 地址未变则忽略 */
            if (code == 700)
            {
                cJSON *data_json = cJSON_GetObjectItem(root, "data");
                cJSON *ip_json = cJSON_GetObjectItem(data_json, "ip");
                cJSON *port_json = cJSON_GetObjectItem(data_json, "port");

                if (ip_json != NULL && port_json != NULL)
                {
                    uint32_t peer_ip = htonl((uint32_t)ip_json->valuedouble);
                    uint16_t peer_port = htons((uint16_t)port_json->valueint);

                    if (g_stun_p2p_state == STUN_P2P_IDLE)
                    {
                        s_stun_peer_ip = peer_ip;
                        s_stun_peer_port = peer_port;
                        stun_post_cmd(STUN_CMD_EXCHANGE_PUNCH, s_stun_peer_ip, s_stun_peer_port, stun_report_mapping_car, mqtt_event_process);
                    }
                    else
                    {
                        stun_p2p_update_peer(peer_ip, peer_port);
                    }
                }
                else
                {
                    ESP_LOGE(__func__, "stun 700 handle fail");
                }
            }

            /* 600(OTA): {"code":600,"url":"https://..."} 后台固件升级
             * (600 已从绑定同步让位, 与遥控器端/smart-car 后台约定一致) */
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

            /* 101(电机)/201(灯光)/800(绑定同步) 为本地手柄控制指令 */
            if (code == 101 || code == 201 || code == 800)
            {
                mqtt_joycon_process(root, code);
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
        /* 手柄控制指令 topic: /ProductKey/DeviceName/user/joycon */
        char mqtt_topic_joycon[64] = {0};
        snprintf(mqtt_topic_joycon, sizeof(mqtt_topic_joycon), "%s/%s/user/joycon", g_dev_mqtt.ProductKey, g_dev_mqtt.DeviceName);
        ESP_LOGI(__func__, "subscribe topic: %s", mqtt_topic_joycon);

        esp_mqtt_client_subscribe(g_mqtt_client, mqtt_topic_joycon, 1);
    }
    break;

    case MQTT_EVENT_DISCONNECTED:
    {
        ESP_LOGW(__func__, "MQTT_EVENT_DISCONNECTED, stop car");
        car_safe_stop(); /* MQTT 断开, 立即停车(失控保护) */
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
    cJSON_AddNumberToObject(root, "type", 2);   // 1: 遥控器 2: 车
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
    cJSON_AddNumberToObject(root, "type", 2);   // 1: 遥控器 2: 车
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

void app_main(void)
{
    ESP_LOGI("FW", "Version: %s", Version);

    /* 电机驱动初始化(5kHz/8bit PWM) + 转向舵机(50Hz) + 灯光继电器 */
    bsp_motor_init();
    bsp_servo_init();
    bsp_light_init();

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    boot0_init();


    esp_netif_init();
    esp_event_loop_create_default();

    esp_timer_create_args_t esp_timer_args = {
        .callback = reset_timer_callback,
    };
    esp_timer_create(&esp_timer_args, &g_reset_timer);

    /* 指令看门狗: 3s 未收到手柄指令自动停车 */
    esp_timer_create_args_t watchdog_timer_args = {
        .callback = cmd_watchdog_callback,
        .name = "cmd_watchdog",
    };
    ESP_ERROR_CHECK(esp_timer_create(&watchdog_timer_args, &g_cmd_watchdog_timer));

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

        /* ESP-NOW 直连链路(应答方): remote 即对端(遥控器) MAC,
         * 接收探测/控制指令, 解析回调复用 mqtt_event_process, 与 MQTT 链路同格式 */
        if (g_bind_remote_dev.is_bind)
        {
            espnow_init(g_bind_remote_dev.remote, ESPNOW_ROLE_RESPONDER, mqtt_event_process);
        }

        /* STUN P2P (responder): 开机即持有公网映射并周期维护(保 NAT TTL),
         * 静默等待遥控器发来 700 交换; 收到即打洞。
         * 长时间无心跳 → 打洞超时静默待命, 只维护映射等下次重连 */
        if (g_bind_remote_dev.is_bind)
        {
            stun_set_role(false); /* responder: 静默待命, 不主动重试交换 */
            stun_set_peer_mac(g_bind_remote_dev.remote); /* 心跳身份校验 */
            stun_post_cmd(STUN_CMD_PUNCH, 0, 0, NULL, mqtt_event_process);
        }
    }
    else
    {
        start_softap();
        start_web_server();
        dns_server_config_t config = DNS_SERVER_CONFIG_SINGLE("*" /* all A queries */, "WIFI_AP_DEF" /* softAP netif ID */);
        start_dns_server(&config);
    }
}
