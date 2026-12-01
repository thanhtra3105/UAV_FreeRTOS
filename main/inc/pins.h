#pragma once
#include "driver/gpio.h"

/* ---- SPI2 (shared: ICM20602 + nRF24L01) ---- */
#define PIN_SPI_SCLK GPIO_NUM_6
#define PIN_SPI_MOSI GPIO_NUM_4
#define PIN_SPI_MISO GPIO_NUM_5
#define PIN_IMU_CS GPIO_NUM_8

#define PIN_NRF_CSN GPIO_NUM_7
#define PIN_NRF_CE GPIO_NUM_10

/* ---- I2C (QMC5883) ---- */

#define PIN_I2C_SDA GPIO_NUM_3
#define PIN_I2C_SCL GPIO_NUM_2

/* ---- Motors (PWM 400Hz) ----
 * GPIO18/19 = USB, GPIO20/21 = UART0. Đổi nếu bạn đang dùng các chân này để
 * debug. Tránh strapping pin GPIO2/8/9 cho ESC. */
#define PIN_MOTOR1 GPIO_NUM_18
#define PIN_MOTOR2 GPIO_NUM_19
#define PIN_MOTOR3 GPIO_NUM_1
#define PIN_MOTOR4 GPIO_NUM_0

/* ---- Tùy chọn: Chân IRQ nRF24L01 & LED báo trạng thái ----
 * Đặt GPIO_NUM_NC nếu chưa nối dây phần cứng.
 * Nếu nối IRQ của nRF24L01 (ví dụ GPIO_NUM_21), ISR sẽ đánh thức nrf_task tức
 * thì. */
#define PIN_NRF_IRQ GPIO_NUM_9
#define PIN_STATUS_LED GPIO_NUM_NC
