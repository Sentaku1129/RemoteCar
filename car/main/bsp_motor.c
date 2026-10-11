#include "bsp_motor.h"

#include "sdkconfig.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "bsp_servo.h"

static const char *TAG = "bsp_motor";

#ifdef MOTOR_DRIVER_BTN7960

/* ==================== BTN7960B / BTS7960 H 桥驱动 ====================
 * 每电机 2 路 PWM: RPWM 有占空比=正转, LPWM 有占空比=反转
 * R_EN/L_EN 硬件直接拉高(接 3.3V), 无需软件控制 */

static const gpio_num_t s_rgpio[MOTOR_ID_MAX] = {
    [MOTOR_LEFT] = BTN_RPWM_LEFT_GPIO,
    [MOTOR_RIGHT] = BTN_RPWM_RIGHT_GPIO,
};

static const gpio_num_t s_lgpio[MOTOR_ID_MAX] = {
    [MOTOR_LEFT] = BTN_LPWM_LEFT_GPIO,
    [MOTOR_RIGHT] = BTN_LPWM_RIGHT_GPIO,
};

static const ledc_channel_t s_rch[MOTOR_ID_MAX] = {
    [MOTOR_LEFT] = LEDC_CHANNEL_0,
    [MOTOR_RIGHT] = LEDC_CHANNEL_3,
};

static const ledc_channel_t s_lch[MOTOR_ID_MAX] = {
    [MOTOR_LEFT] = LEDC_CHANNEL_1,
    [MOTOR_RIGHT] = LEDC_CHANNEL_4,
};

#else /* ==================== L298N 驱动 ==================== */

/* 方向引脚: [motor_id][0]=INx_1, [motor_id][1]=INx_2 */
static const gpio_num_t s_dir_gpio[MOTOR_ID_MAX][2] = {
    [MOTOR_LEFT] = {L298N_IN1_GPIO, L298N_IN2_GPIO},
    [MOTOR_RIGHT] = {L298N_IN3_GPIO, L298N_IN4_GPIO},
};

/* 使能/PWM 引脚 */
static const gpio_num_t s_en_gpio[MOTOR_ID_MAX] = {
    [MOTOR_LEFT] = L298N_ENA_GPIO,
    [MOTOR_RIGHT] = L298N_ENB_GPIO,
};

static ledc_channel_t s_en_channel[MOTOR_ID_MAX] = {
    [MOTOR_LEFT] = LEDC_CHANNEL_0,
    [MOTOR_RIGHT] = LEDC_CHANNEL_1,
};

#endif

static bool s_motor_inited = false;

/* 统一的电机输出状态: 分离'算出该输出什么'与'怎么写到硬件' */
typedef struct
{
    int fwd_duty;   /* 正转方向占空比 0~255 */
    int rev_duty;   /* 反转方向占空比 0~255 */
} motor_out_t;

/* 把逻辑方向+占空比折算成两路输出
 * 刹车 = 双路满占空比(BTN 下双 PWM 同时为高; L298N 下由 apply 映射为 IN1=IN2=1) */
static motor_out_t motor_out_calc(motor_dir_t dir, uint8_t duty)
{
    motor_out_t out = {0, 0};

    switch (dir)
    {
    case MOTOR_DIR_FORWARD:
        out.fwd_duty = duty;
        break;
    case MOTOR_DIR_BACKWARD:
        out.rev_duty = duty;
        break;
    case MOTOR_DIR_BRAKE:
        out.fwd_duty = MOTOR_PWM_DUTY_MAX;
        out.rev_duty = MOTOR_PWM_DUTY_MAX;
        break;
    case MOTOR_DIR_STOP:
    default:
        break;
    }

    return out;
}

static void motor_pwm_write(ledc_channel_t ch, uint32_t duty)
{
    ESP_ERROR_CHECK(ledc_set_duty(LEDC_LOW_SPEED_MODE, ch, duty));
    ESP_ERROR_CHECK(ledc_update_duty(LEDC_LOW_SPEED_MODE, ch));
}

#ifdef MOTOR_DRIVER_BTN7960

/* BTN7960B: 两路 PWM 直接表达方向+速度, 无需方向 GPIO */
static void motor_outputs_apply(motor_id_t id, motor_out_t out)
{
    motor_pwm_write(s_rch[id], out.fwd_duty);
    motor_pwm_write(s_lch[id], out.rev_duty);
}

static void motor_dir_gpio_write(motor_id_t id, motor_dir_t dir)
{
    (void)id;
    (void)dir; /* BTN 架构无独立方向脚 */
}

#else /* L298N */

/* L298N: GPIO 定方向 + 单路 PWM 定速度 */
static void motor_outputs_apply(motor_id_t id, motor_out_t out)
{
    int in1 = 0, in2 = 0;
    int duty = 0;

    if (out.fwd_duty > 0 && out.rev_duty == 0)
    {
        in1 = 1;
        in2 = 0;
        duty = out.fwd_duty;
    }
    else if (out.rev_duty > 0 && out.fwd_duty == 0)
    {
        in1 = 0;
        in2 = 1;
        duty = out.rev_duty;
    }
    else if (out.fwd_duty > 0 && out.rev_duty > 0)
    {
        in1 = 1;
        in2 = 1;
        duty = 0;
    }
    else
    {
        in1 = 0;
        in2 = 0;
        duty = 0;
    }

    gpio_set_level(s_dir_gpio[id][0], in1);
    gpio_set_level(s_dir_gpio[id][1], in2);
    motor_pwm_write(s_en_channel[id], duty);
}

static void motor_dir_gpio_write(motor_id_t id, motor_dir_t dir)
{
    /* 先把占空比归零再切方向, 避免换向瞬间桥臂直通 */
    motor_outputs_apply(id, motor_out_calc(dir, 0));
}

#endif

void bsp_motor_init(void)
{
    if (s_motor_inited)
    {
        return;
    }

#ifdef MOTOR_DRIVER_BTN7960
    /* BTN7960B: 4 路 PWM (RPWM/LPWM x 左右电机), R_EN/L_EN 硬件拉高 */
    ledc_timer_config_t ledc_timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_num = LEDC_TIMER_0,
        .duty_resolution = MOTOR_PWM_RES_8BIT,
        .freq_hz = MOTOR_PWM_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&ledc_timer));

    for (int i = 0; i < MOTOR_ID_MAX; i++)
    {
        ledc_channel_config_t r_ch = {
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel = s_rch[i],
            .timer_sel = LEDC_TIMER_0,
            .intr_type = LEDC_INTR_DISABLE,
            .gpio_num = s_rgpio[i],
            .duty = 0,
            .hpoint = 0,
        };
        ESP_ERROR_CHECK(ledc_channel_config(&r_ch));

        ledc_channel_config_t l_ch = {
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel = s_lch[i],
            .timer_sel = LEDC_TIMER_0,
            .intr_type = LEDC_INTR_DISABLE,
            .gpio_num = s_lgpio[i],
            .duty = 0,
            .hpoint = 0,
        };
        ESP_ERROR_CHECK(ledc_channel_config(&l_ch));
    }

    s_motor_inited = true;
    ESP_LOGI(TAG, "BTN7960B H-bridge init ok: L=%d/%d R=%d/%d (RPWM/LPWM) @%dHz/%dbit",
             BTN_RPWM_LEFT_GPIO, BTN_LPWM_LEFT_GPIO,
             BTN_RPWM_RIGHT_GPIO, BTN_LPWM_RIGHT_GPIO,
             MOTOR_PWM_FREQ_HZ, MOTOR_PWM_RES_8BIT);
#else
    /* 1. 方向引脚初始化: 输出 + 默认低电平(配合外部 10k 下拉, 上电无毛刺) */
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << L298N_IN1_GPIO) | (1ULL << L298N_IN2_GPIO) |
                        (1ULL << L298N_IN3_GPIO) | (1ULL << L298N_IN4_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE, /* 外部已有 10k 下拉 */
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io_conf));

    /* 全部拉低 -> 电机停转 */
    for (int i = 0; i < MOTOR_ID_MAX; i++)
    {
        motor_dir_gpio_write(i, MOTOR_DIR_STOP);
    }

    /* 2. LEDC PWM 初始化: 5kHz / 8bit */
    ledc_timer_config_t ledc_timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_num = LEDC_TIMER_0,
        .duty_resolution = MOTOR_PWM_RES_8BIT,
        .freq_hz = MOTOR_PWM_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&ledc_timer));

    for (int i = 0; i < MOTOR_ID_MAX; i++)
    {
        ledc_channel_config_t ledc_channel = {
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel = s_en_channel[i],
            .timer_sel = LEDC_TIMER_0,
            .intr_type = LEDC_INTR_DISABLE,
            .gpio_num = s_en_gpio[i],
            .duty = 0, /* 占空比 0 -> 电机不转 */
            .hpoint = 0,
        };
        ESP_ERROR_CHECK(ledc_channel_config(&ledc_channel));
    }

    s_motor_inited = true;
    ESP_LOGI(TAG, "L298N motor init ok: IN=%d/%d/%d/%d, ENA=%d(PWM0), ENB=%d(PWM1) @%dHz/%dbit",
             L298N_IN1_GPIO, L298N_IN2_GPIO, L298N_IN3_GPIO, L298N_IN4_GPIO,
             L298N_ENA_GPIO, L298N_ENB_GPIO, MOTOR_PWM_FREQ_HZ, MOTOR_PWM_RES_8BIT);
#endif
}

void bsp_motor_set_speed(motor_id_t id, uint8_t speed)
{
    if (!s_motor_inited || id >= MOTOR_ID_MAX)
    {
        return;
    }

    /* speed 为 uint8_t, 上限即 MOTOR_PWM_DUTY_MAX(255), 无需再钳位
     * 语义: 按前进方向解释速度 */
    motor_outputs_apply(id, motor_out_calc(MOTOR_DIR_FORWARD, speed));
}

void bsp_motor_set_dir(motor_id_t id, motor_dir_t dir)
{
    if (!s_motor_inited || id >= MOTOR_ID_MAX)
    {
        return;
    }

    motor_dir_gpio_write(id, dir);
}

void bsp_motor_run(motor_id_t id, motor_dir_t dir, uint8_t speed)
{
    if (id >= MOTOR_ID_MAX)
    {
        return;
    }

    if (speed == 0 || dir == MOTOR_DIR_STOP || dir == MOTOR_DIR_BRAKE)
    {
        motor_outputs_apply(id, motor_out_calc(dir, 0));
        return;
    }

    motor_outputs_apply(id, motor_out_calc(dir, speed));
}

void bsp_motor_set(motor_id_t id, int speed)
{
    if (id >= MOTOR_ID_MAX)
    {
        return;
    }

    /* 钳位到 -255 ~ 255 */
    if (speed > MOTOR_PWM_DUTY_MAX)
    {
        speed = MOTOR_PWM_DUTY_MAX;
    }
    else if (speed < -MOTOR_PWM_DUTY_MAX)
    {
        speed = -MOTOR_PWM_DUTY_MAX;
    }

    motor_dir_t dir;
    uint8_t duty;

    if (speed > 0)
    {
        dir = MOTOR_DIR_FORWARD;
        duty = (uint8_t)speed;
    }
    else if (speed < 0)
    {
        dir = MOTOR_DIR_BACKWARD;
        duty = (uint8_t)(-speed);
    }
    else
    {
        dir = MOTOR_DIR_STOP;
        duty = 0;
    }

    /* 先把占空比归零再切换方向, 避免正反转瞬间桥臂直通风险/大电流冲击
     * BTN7960B 双 PWM 架构下, 先双零再给新占空比天然满足该时序 */
    motor_outputs_apply(id, motor_out_calc(dir, 0));
    motor_outputs_apply(id, motor_out_calc(dir, duty));
}

void car_run(car_dir_t dir, uint8_t speed)
{
    /* 后驱车: 两个后轮同向转动, 转向由舵机完成 */
    motor_dir_t wheel_dir = MOTOR_DIR_STOP;

    switch (dir)
    {
    case CAR_DIR_FORWARD:
    case CAR_DIR_LEFT:      /* 舵机打左舵, 后轮仍前进 */
    case CAR_DIR_RIGHT:     /* 舵机打右舵, 后轮仍前进 */
        wheel_dir = MOTOR_DIR_FORWARD;
        break;

    case CAR_DIR_BACKWARD:
        wheel_dir = MOTOR_DIR_BACKWARD;
        break;

    case CAR_DIR_STOP:
    default:
        wheel_dir = MOTOR_DIR_STOP;
        speed = 0;
        break;
    }

    /* 转向舵机 */
    switch (dir)
    {
    case CAR_DIR_LEFT:
        bsp_servo_set_angle(STEER_LEFT_ANGLE);
        break;
    case CAR_DIR_RIGHT:
        bsp_servo_set_angle(STEER_RIGHT_ANGLE);
        break;
    default: /* FORWARD/BACKWARD/STOP 均回中 */
        bsp_servo_set_angle(STEER_CENTER_ANGLE);
        break;
    }

    bsp_motor_run(MOTOR_LEFT, wheel_dir, speed);
    bsp_motor_run(MOTOR_RIGHT, wheel_dir, speed);
}

void car_stop(void)
{
    for (int i = 0; i < MOTOR_ID_MAX; i++)
    {
        motor_outputs_apply(i, motor_out_calc(MOTOR_DIR_STOP, 0));
    }
}

void car_brake(void)
{
    for (int i = 0; i < MOTOR_ID_MAX; i++)
    {
        motor_outputs_apply(i, motor_out_calc(MOTOR_DIR_BRAKE, 0));
    }
}
