#ifndef _BSP_ESPNOW_H_
#define _BSP_ESPNOW_H_

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

/* 链路探测与保活参数 */
#define ESPNOW_PROBE_INTERVAL_MS   500   /* 本地链路心跳周期 */
#define ESPNOW_PROBE_TIMEOUT_CNT   3     /* 连续 N 个心跳周期无应答判定链路失效 */
#define ESPNOW_LINK_RETRY_MS       2000  /* 云端模式下重试本地链路的间隔 */

/* 链路类型 */
typedef enum
{
    ESPNOW_LINK_CLOUD = 0,   /* 走 MQTT 云端 */
    ESPNOW_LINK_LOCAL,       /* 走 ESP-NOW 直连 */
} espnow_link_t;

/* 设备角色 */
typedef enum
{
    ESPNOW_ROLE_INITIATOR = 0,  /* 遥控器: 主动探测, 维护链路状态 */
    ESPNOW_ROLE_RESPONDER,      /* 车: 应答探测, 解析控制指令 */
} espnow_role_t;

/* 发送到 bsp_espnow 的消息 */
typedef struct
{
    char *data;    /* JSON 字符串 (动态分配, 发送失败由本模块释放) */
    bool dynamic;  /* data 是否为堆内存 */
} espnow_msg_t;

extern bool g_espnow_link_ok;        /* 本地链路是否可用 */
extern espnow_link_t g_espnow_link;  /* 当前生效链路 */

/**
 * @brief 初始化 ESP-NOW 并注册对端
 * @param peer_mac_str 对端 STA MAC 字符串 ("AABBCCDDEEFF"), 空串/NULL 则不启用
 * @param role 设备角色 (遥控器=INITIATOR, 车=RESPONDER)
 * @param parser 收到非心跳消息的解析回调 (车端传 mqtt_event_process, 遥控器可传 NULL)
 * @return ESP_OK / 错误码
 */
esp_err_t espnow_init(const char *peer_mac_str, espnow_role_t role, void (*parser)(const char *));

/**
 * @brief 反初始化 (WiFi 断开/重配网时调用)
 */
void espnow_deinit(void);

/**
 * @brief 投递一条 JSON 消息到 ESP-NOW 发送队列 (线程安全)
 * @note  dynamic=true 时, 队列满或发送失败由本模块负责释放
 */
esp_err_t espnow_send_json(const char *json, bool dynamic);

#endif
