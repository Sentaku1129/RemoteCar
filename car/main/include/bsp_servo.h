#ifndef _BSP_SERVO_H_
#define _BSP_SERVO_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 转向舵机引脚 */
#define SERVO_GPIO              13

/* 舵机参数: 0°~180° 对应 0.5ms~2.5ms, 周期 20ms(50Hz) */
#define SERVO_PWM_FREQ_HZ       50
#define SERVO_MIN_PULSE_US      500                 /* 0° */
#define SERVO_MAX_PULSE_US      2500                /* 180° */

#define SERVO_ANGLE_MIN         0
#define SERVO_ANGLE_MAX         180

/* 转向角度映射: 0°=左满舵, 90°=回中, 180°=右满舵
 * 实车方向装反了就交换左右两个宏 */
#define STEER_LEFT_ANGLE        0
#define STEER_CENTER_ANGLE      90
#define STEER_RIGHT_ANGLE       180

/**
 * @brief 初始化转向舵机(LEDC TIMER_1, 50Hz), 上电自动回中(90°)
 * @note  与电机 PWM(5kHz TIMER_0) 使用不同定时器, 互不影响
 */
void bsp_servo_init(void);

/**
 * @brief 设置舵机角度
 * @param angle 0~180, 超出范围自动钳位
 */
void bsp_servo_set_angle(int angle);

/**
 * @brief 直接设置脉宽(微秒), 用于精细标定
 * @param us 500~2500, 超出范围自动钳位
 */
void bsp_servo_set_pulse_us(uint32_t us);

#ifdef __cplusplus
}
#endif

#endif
