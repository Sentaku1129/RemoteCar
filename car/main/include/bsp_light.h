#ifndef _BSP_LIGHT_H_
#define _BSP_LIGHT_H_

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 灯光继电器控制引脚 */
#define LIGHT_RELAY_GPIO    4

/**
 * @brief 初始化灯光继电器 GPIO(默认关闭, 低电平)
 * @note  若继电器为高电平触发, 上电默认输出低 = 灯灭
 */
void bsp_light_init(void);

/**
 * @brief 设置灯光开关
 * @param on true=开灯, false=关灯
 */
void bsp_light_set(bool on);

/**
 * @brief 读取当前灯光状态
 */
bool bsp_light_get(void);

#ifdef __cplusplus
}
#endif

#endif
