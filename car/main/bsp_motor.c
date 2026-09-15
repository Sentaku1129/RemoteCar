#include "bsp_motor.h"

#include "sdkconfig.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "bsp_servo.h"

static const char *TAG = "bsp_motor";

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

static bool s_motor_inited = false;

static void motor_dir_gpio_write(motor_id_t id, motor_dir_t dir)
{
    int in1 = 0, in2 = 0;

    switch (dir)
    {
    case MOTOR_DIR_FORWARD:
        in1 = 1;
        in2 = 0;
        break;
    case MOTOR_DIR_BACKWARD:
        in1 = 0;
        in2 = 1;
        break;
    case MOTOR_DIR_BRAKE:
        in1 = 1;
        in2 = 1;
        break;
    case MOTOR_DIR_STOP:
    default:
        in1 = 0;
        in2 = 0;
        break;
    }

    gpio_set_level(s_dir_gpio[id][0], in1);
    gpio_set_level(s_dir_gpio[id][1], in2);
}

void bsp_motor_init(void)
{
    if (s_motor_inited)
    {
        return;
    }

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
}

void bsp_motor_set_speed(motor_id_t id, uint8_t speed)
{
    if (!s_motor_inited || id >= MOTOR_ID_MAX)
    {
        return;
    }

    /* speed 为 uint8_t, 上限即 MOTOR_PWM_DUTY_MAX(255), 无需再钳位 */

    ESP_ERROR_CHECK(ledc_set_duty(LEDC_LOW_SPEED_MODE, s_en_channel[id], speed));
    ESP_ERROR_CHECK(ledc_update_duty(LEDC_LOW_SPEED_MODE, s_en_channel[id]));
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
        motor_dir_gpio_write(id, dir);
        bsp_motor_set_speed(id, 0);
        return;
    }

    motor_dir_gpio_write(id, dir);   /* 先定方向 */
    bsp_motor_set_speed(id, speed);  /* 再给速度 */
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

    /* 先把占空比归零再切换方向, 避免正反转瞬间桥臂直通风险/大电流冲击 */
    bsp_motor_set_speed(id, 0);
    motor_dir_gpio_write(id, dir);
    if (duty > 0)
    {
        bsp_motor_set_speed(id, duty);
    }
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
        motor_dir_gpio_write(i, MOTOR_DIR_STOP);
        bsp_motor_set_speed(i, 0);
    }
}

void car_brake(void)
{
    for (int i = 0; i < MOTOR_ID_MAX; i++)
    {
        bsp_motor_set_speed(i, 0);
        motor_dir_gpio_write(i, MOTOR_DIR_BRAKE);
    }
}
