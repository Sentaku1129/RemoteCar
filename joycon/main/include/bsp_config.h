#ifndef _BSP_CONFIG_
#define _BSP_CONFIG_

#define user_malloc(size, caps) heap_caps_malloc(size, caps)
#define user_iram_malloc(size, caps) heap_caps_malloc(size, MALLOC_CAP_8BIT | MALLOC_CAP_SPIRAM)
#define user_free(msg, ptr) free(ptr)

#define HTTPS_HOST "https://smart-car.sentaku.trade"

// 版本号: 手动维护的语义版本 + 编译器自动生成的编译日期和时间。
// __DATE__ 形如 "Jul 26 2026"，__TIME__ 形如 "23:27:06"。
#define Version "V1.0.1 " __DATE__ " " __TIME__

typedef enum
{
    beep_none = 0,
    beep_button,
    beep_continue,
} beep_msg_t;

typedef struct
{
    char dev_ssid[32];
    char dev_pswd[32];
    char dev_mac[13];
    char remote_mac[13];
    char dev_name[32];
} dev_config_t;

typedef struct
{
    char ProductKey[16];
    char DeviceName[13];
    char DeviceSecret[36];
} dev_mqtt_t;

typedef struct
{
    uint8_t *data;
    int32_t length;
    uint32_t maxlen;
} file_stream_t;

typedef struct
{
    char remote[32];  /* 绑定对端设备标识, 实际为对端 STA MAC "AABBCCDDEEFF", 兼作 ESP-NOW peer 地址 */
    bool is_bind;
} bind_remote_dev_t;

#define dev_host_web  "http://192.168.4.1"

#define NVS_SYS_CONFIG      "JOYSTICK"
#define NVS_SYS_WIFI_SSID   "wifissid"
#define NVS_SYS_WIFI_PSWD   "wifipswd"
#define NVS_SYS_DEV_NAME    "devname"

#define NVS_SYS_LEFT_X_OFFSET   "left_x_offset"
#define NVS_SYS_LEFT_Y_OFFSET   "left_y_offset"
#define NVS_SYS_RIGHT_X_OFFSET   "right_x_offset"
#define NVS_SYS_RIGHT_Y_OFFSET   "right_y_offset"

// soft ap
#define SOFT_AP_SSID        "JOYSTICK_AP"
#define SOFT_AP_PSWD        "88888888"

extern bool g_wifi_connected;
extern int g_wifi_rssi;

extern dev_config_t g_dev_config;
extern bind_remote_dev_t g_bind_remote_dev;
extern QueueHandle_t publish_queue;
extern QueueHandle_t beep_queue;

typedef struct
{
    char *data;
    bool dynamic;
}mqtt_message_t;


extern const char root_start[]         asm("_binary_root_html_start");
extern const char root_end[]           asm("_binary_root_html_end");

#endif
