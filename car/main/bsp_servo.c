#include "bsp_servo.h"

#include "sdkconfig.h"
#include "esp_log.h"
#include "driver/ledc.h"

static const char *TAG = "bsp_servo";

#define SERVO_TIMER         LEDC_TIMER_1
#define SERVO_CHANNEL       LEDC_CHANNEL_2
#define SERVO_MODE          LEDC_LOW_SPEED_MODE
#define SERVO_DUTY_MAX      ((1 << 14) - 1)  /* 14bit */
#define SERVO_PERIOD_US     20000             /* 50Hz -> 20ms */

static bool s_servo_inited = false;

static uint32_t pulse_us_to_duty(uint32_t pulse_us)
{
    return (uint32_t)(((uint64_t)pulse_us * SERVO_DUTY_MAX) / SERVO_PERIOD_US);
}

static uint32_t angle_to_pulse_us(int angle)
{
    /* 角度 -> 脉宽线性映射: 0.5ms(0°) ~ 2.5ms(180°) */
    return SERVO_MIN_PULSE_US +
           (uint32_t)((SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US) * angle / SERVO_ANGLE_MAX);
}

void bsp_servo_init(void)
{
    if (s_servo_inited)
    {
        return;
    }

    /* 与电机 PWM(5kHz, TIMER_0) 使用不同定时器, 互不影响 */
    ledc_timer_config_t ledc_timer = {
        .speed_mode = SERVO_MODE,
        .timer_num = SERVO_TIMER,
        .duty_resolution = LEDC_TIMER_14_BIT,
        .freq_hz = SERVO_PWM_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&ledc_timer));

    ledc_channel_config_t ledc_channel = {
        .speed_mode = SERVO_MODE,
        .channel = SERVO_CHANNEL,
        .timer_sel = SERVO_TIMER,
        .intr_type = LEDC_INTR_DISABLE,
        .gpio_num = SERVO_GPIO,
        .duty = pulse_us_to_duty(angle_to_pulse_us(STEER_CENTER_ANGLE)), /* 上电回中 */
        .hpoint = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ledc_channel));

    s_servo_inited = true;
    ESP_LOGI(TAG, "steering servo init ok: gpio=%d, 50Hz/14bit, %.2fms~%.2fms, center=%d",
             SERVO_GPIO, SERVO_MIN_PULSE_US / 1000.0, SERVO_MAX_PULSE_US / 1000.0, STEER_CENTER_ANGLE);
}

void bsp_servo_set_angle(int angle)
{
    if (!s_servo_inited)
    {
        return;
    }

    if (angle < SERVO_ANGLE_MIN)
    {
        angle = SERVO_ANGLE_MIN;
    }
    else if (angle > SERVO_ANGLE_MAX)
    {
        angle = SERVO_ANGLE_MAX;
    }

    uint32_t duty = pulse_us_to_duty(angle_to_pulse_us(angle));
    ESP_ERROR_CHECK(ledc_set_duty(SERVO_MODE, SERVO_CHANNEL, duty));
    ESP_ERROR_CHECK(ledc_update_duty(SERVO_MODE, SERVO_CHANNEL));
}

void bsp_servo_set_pulse_us(uint32_t us)
{
    if (!s_servo_inited)
    {
        return;
    }

    if (us < SERVO_MIN_PULSE_US)
    {
        us = SERVO_MIN_PULSE_US;
    }
    else if (us > SERVO_MAX_PULSE_US)
    {
        us = SERVO_MAX_PULSE_US;
    }

    uint32_t duty = pulse_us_to_duty(us);
    ESP_ERROR_CHECK(ledc_set_duty(SERVO_MODE, SERVO_CHANNEL, duty));
    ESP_ERROR_CHECK(ledc_update_duty(SERVO_MODE, SERVO_CHANNEL));
}
