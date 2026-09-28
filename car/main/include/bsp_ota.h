#ifndef _BSP_OTA_H_
#define _BSP_OTA_H_

/**
 * @brief 同步执行 OTA（阻塞直到成功重启或失败返回）
 * @param url 固件下载地址（https://ota.sentaku.trade/...）
 */
void ota_start(const char *url);

/**
 * @brief 异步执行 OTA（新建任务，立即返回；MQTT 回调里用这个）
 * @param url 固件下载地址（内部 strdup，调用方无需保活）
 */
void ota_start_async(const char *url);

/** OTA 任务体（内部使用） */
void ota_task(void *arg);

#endif
