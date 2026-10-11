#ifndef _BSP_MOTOR_H_
#define _BSP_MOTOR_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ==================== 驱动芯片选择 ====================
 * 默认: L298N (2 GPIO 方向 + 1 PWM 调速)
 * 定义 MOTOR_DRIVER_BTN7960 后: BTN7960B/BTS7960 H 桥 (RPWM/LPWM 双 PWM 控方向+速度)
 * 在 CMakeLists.txt 的组件编译定义或本文件顶部开启: */
#define MOTOR_DRIVER_BTN7960

#ifdef MOTOR_DRIVER_BTN7960
/* BTN7960B H 桥: 每电机 2 路 PWM, R_EN/L_EN 硬件直接拉高(接 3.3V) */
#define BTN_RPWM_LEFT_GPIO     25      /* 左电机 RPWM (LEDC CH0) */
#define BTN_LPWM_LEFT_GPIO     26      /* 左电机 LPWM (LEDC CH1) */
#define BTN_RPWM_RIGHT_GPIO    32      /* 右电机 RPWM (LEDC CH3) */
#define BTN_LPWM_RIGHT_GPIO    33      /* 右电机 LPWM (LEDC CH4) */
/* 原接线中的 27(ENA)/14(ENB) 释放不用; CH2 保留给舵机(TIMRE_1) */
#else
/* L298N 引脚定义(均外接 10k 下拉电阻, 上电默认可靠为低电平) */
#define L298N_IN1_GPIO      25      /* 左电机方向 1 */
#define L298N_IN2_GPIO      26      /* 左电机方向 2 */
#define L298N_ENA_GPIO      27      /* 左电机使能/调速 PWM */
#define L298N_IN3_GPIO      32      /* 右电机方向 1 */
#define L298N_IN4_GPIO      33      /* 右电机方向 2 */
#define L298N_ENB_GPIO      14      /* 右电机使能/调速 PWM */
#endif

/* PWM 配置: 5kHz / 8bit, 占空比 0~255 (BTN7960B 支持 1~25kHz, 无需调整) */
#define MOTOR_PWM_FREQ_HZ       5000
#define MOTOR_PWM_RES_8BIT      8
#define MOTOR_PWM_DUTY_MAX      255

typedef enum
{
    MOTOR_LEFT = 0,     /* 左电机 (ENA/IN1/IN2) */
    MOTOR_RIGHT,        /* 右电机 (ENB/IN3/IN4) */
    MOTOR_ID_MAX,
} motor_id_t;

typedef enum
{
    MOTOR_DIR_STOP = 0, /* 滑行停止: IN1=0 IN2=0, PWM=0 */
    MOTOR_DIR_FORWARD,  /* 正转:     IN1=1 IN2=0 */
    MOTOR_DIR_BACKWARD, /* 反转:     IN1=0 IN2=1 */
    MOTOR_DIR_BRAKE,    /* 刹车:     IN1=1 IN2=1, PWM=0 */
} motor_dir_t;

typedef enum
{
    CAR_DIR_STOP = 0,
    CAR_DIR_FORWARD,    /* 前进 */
    CAR_DIR_BACKWARD,   /* 后退 */
    CAR_DIR_LEFT,       /* 左转 */
    CAR_DIR_RIGHT,      /* 右转 */
} car_dir_t;

/**
 * @brief 初始化电机驱动(方向 GPIO + LEDC PWM)
 *        初始化后两个电机处于停止状态(PWM 占空比为 0)
 */
void bsp_motor_init(void);

/**
 * @brief 设置单个电机速度
 * @param id    电机编号
 * @param speed 0~255 (MOTOR_PWM_DUTY_MAX)
 */
void bsp_motor_set_speed(motor_id_t id, uint8_t speed);

/**
 * @brief 设置单个电机转向
 */
void bsp_motor_set_dir(motor_id_t id, motor_dir_t dir);

/**
 * @brief 驱动单个电机
 * @note  speed=0 时自动进入滑行停止
 */
void bsp_motor_run(motor_id_t id, motor_dir_t dir, uint8_t speed);

/**
 * @brief 带符号速度控制单个电机
 * @param speed -255~255: 正值正转, 负值反转, 0 停止(自动钳位)
 * @note  换向前会先切断 PWM, 避免大电流突变
 */
void bsp_motor_set(motor_id_t id, int speed);

/**
 * @brief 整车运动控制
 * @param dir   前进/后退/左转/右转/停止
 * @param speed 0~255
 */
void car_run(car_dir_t dir, uint8_t speed);

/**
 * @brief 整车滑行停止(占空比归零, 方向引脚拉低)
 */
void car_stop(void);

/**
 * @brief 整车刹车(四个方向引脚全部拉高)
 */
void car_brake(void);

#ifdef __cplusplus
}
#endif

#endif
