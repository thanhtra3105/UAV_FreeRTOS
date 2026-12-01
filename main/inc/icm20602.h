#pragma once
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_err.h"
#include <stdint.h>

typedef struct {
  float x, y, z;
} vec3f_t;

typedef struct {
  spi_device_handle_t spi;
  vec3f_t accel;     /* g   */
  vec3f_t gyro;      /* dps (đã trừ bias) */
  float temperature; /* °C  */
  vec3f_t gyro_bias; /* dps */
  vec3f_t accel_bias;
} icm20602_t;

/* Gyro ±2000dps, Accel ±8g, ODR nội 1kHz.
 * Bus SPI phải được spi_bus_initialize() trước.  */
esp_err_t icm20602_init(icm20602_t *imu, spi_host_device_t host, gpio_num_t cs);

/* Đọc 14 byte burst: accel + temp + gyro. Gọi từ task 400Hz. */
esp_err_t icm20602_read(icm20602_t *imu);

/* Đặt drone đứng yên nằm phẳng, lấy trung bình để tìm gyro bias và accel bias. */
esp_err_t icm20602_calibrate(icm20602_t *imu, int samples);
