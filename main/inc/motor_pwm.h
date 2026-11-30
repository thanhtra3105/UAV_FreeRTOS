#pragma once
#include <stdint.h>
#include "esp_err.h"
#include "driver/gpio.h"

#define MOTOR_COUNT        4
#define MOTOR_PWM_FREQ_HZ  400
#define MOTOR_US_MIN       1000
#define MOTOR_US_MAX       2000

/* LEDC low-speed, timer 13-bit @ 400Hz. Mặc định xuất 1000us (ESC arm). */
esp_err_t motor_pwm_init(const gpio_num_t pins[MOTOR_COUNT]);

/* Độ rộng xung theo us (1000..2000), tự clamp. */
void motor_pwm_write_us(int motor, uint16_t us);
void motor_pwm_write_all_us(const uint16_t us[MOTOR_COUNT]);
void motor_pwm_stop_all(void);
