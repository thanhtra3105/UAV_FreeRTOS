#include "motor_pwm.h"
#include "driver/ledc.h"

#define PWM_RES_BITS   LEDC_TIMER_13_BIT
#define PWM_MAX_DUTY   (1u << 13)                         /* 8192 */
#define PWM_PERIOD_US  (1000000u / MOTOR_PWM_FREQ_HZ)     /* 2500us */

static uint32_t us_to_duty(uint16_t us)
{
    if (us < MOTOR_US_MIN) us = MOTOR_US_MIN;
    if (us > MOTOR_US_MAX) us = MOTOR_US_MAX;
    return ((uint32_t)us * PWM_MAX_DUTY) / PWM_PERIOD_US;  /* 1000us -> 3276, 2000us -> 6553 */
}

esp_err_t motor_pwm_init(const gpio_num_t pins[MOTOR_COUNT])
{
    ledc_timer_config_t timer = {
        .speed_mode      = LEDC_LOW_SPEED_MODE,   /* C3 chỉ có low-speed */
        .duty_resolution = PWM_RES_BITS,
        .timer_num       = LEDC_TIMER_0,
        .freq_hz         = MOTOR_PWM_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    esp_err_t err = ledc_timer_config(&timer);
    if (err != ESP_OK) return err;

    for (int i = 0; i < MOTOR_COUNT; i++) {
        ledc_channel_config_t ch = {
            .gpio_num   = pins[i],
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel    = (ledc_channel_t)i,
            .timer_sel  = LEDC_TIMER_0,
            .duty       = us_to_duty(MOTOR_US_MIN),
            .hpoint     = 0,
        };
        err = ledc_channel_config(&ch);
        if (err != ESP_OK) return err;
    }
    return ESP_OK;
}

void motor_pwm_write_us(int motor, uint16_t us)
{
    if (motor < 0 || motor >= MOTOR_COUNT) return;
    ledc_set_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)motor, us_to_duty(us));
    ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)motor);
}

void motor_pwm_write_all_us(const uint16_t us[MOTOR_COUNT])
{
    for (int i = 0; i < MOTOR_COUNT; i++) motor_pwm_write_us(i, us[i]);
}

void motor_pwm_stop_all(void)
{
    for (int i = 0; i < MOTOR_COUNT; i++) motor_pwm_write_us(i, MOTOR_US_MIN);
}
