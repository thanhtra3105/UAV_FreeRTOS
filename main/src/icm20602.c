#include "icm20602.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "icm20602";

/* Registers */
#define REG_SMPLRT_DIV 0x19
#define REG_CONFIG 0x1A
#define REG_GYRO_CONFIG 0x1B
#define REG_ACCEL_CONFIG 0x1C
#define REG_ACCEL_CONFIG2 0x1D
#define REG_ACCEL_XOUT_H 0x3B
#define REG_SIGNAL_RESET 0x68
#define REG_USER_CTRL 0x6A
#define REG_PWR_MGMT_1 0x6B
#define REG_PWR_MGMT_2 0x6C
#define REG_I2C_IF 0x70
#define REG_WHO_AM_I 0x75

#define ICM20602_WHO_AM_I_VAL 0x12

/* Gyro DLPF_CFG: 1=176Hz, 2=92Hz, 3=41Hz (ODR 1kHz). 92Hz là điểm khởi đầu hợp
 * lý cho loop 400Hz */
#define GYRO_DLPF_CFG 0x02
/* Accel A_DLPF_CFG: 2 = 99Hz */
#define ACCEL_DLPF_CFG 0x02

#define ACCEL_LSB_PER_G 4096.0f /* ±8g    */
#define GYRO_LSB_PER_DPS 16.4f  /* ±2000  */

static esp_err_t read_regs(icm20602_t *imu, uint8_t reg, uint8_t *buf,
                           size_t len) {
  spi_transaction_t t = {
      .cmd = reg | 0x80,
      .length = 8 * len,
      .rxlength = 8 * len,
      .rx_buffer = buf,
  };
  return spi_device_polling_transmit(imu->spi, &t);
}

static esp_err_t write_reg(icm20602_t *imu, uint8_t reg, uint8_t val) {
  spi_transaction_t t = {
      .cmd = reg & 0x7F,
      .length = 8,
      .tx_buffer = &val,
  };
  return spi_device_polling_transmit(imu->spi, &t);
}

esp_err_t icm20602_init(icm20602_t *imu, spi_host_device_t host,
                        gpio_num_t cs) {
  imu->gyro_bias = (vec3f_t){0, 0, 0};

  spi_device_interface_config_t dev = {
      .command_bits = 8,
      .clock_speed_hz = 4 * 1000 * 1000,
      .mode = 0,
      .spics_io_num = cs,
      .queue_size = 2,
  };
  esp_err_t err = spi_bus_add_device(host, &dev, &imu->spi);
  if (err != ESP_OK)
    return err;

  vTaskDelay(pdMS_TO_TICKS(100));

  /* Reset */
  write_reg(imu, REG_PWR_MGMT_1, 0x80);
  vTaskDelay(pdMS_TO_TICKS(100));
  write_reg(imu, REG_SIGNAL_RESET, 0x03); /* reset gyro + accel path */
  vTaskDelay(pdMS_TO_TICKS(100));

  /* Clock = PLL, tắt I2C để chỉ dùng SPI */
  write_reg(imu, REG_PWR_MGMT_1, 0x01);
  write_reg(imu, REG_I2C_IF, 0x40);
  vTaskDelay(pdMS_TO_TICKS(10));

  uint8_t id = 0;
  read_regs(imu, REG_WHO_AM_I, &id, 1);
  if (id == 0x00 || id == 0xFF) {
    ESP_LOGE(TAG, "WHO_AM_I = 0x%02X (mất kết nối SPI)", id);
    return ESP_ERR_NOT_FOUND;
  }
  if (id != ICM20602_WHO_AM_I_VAL) {
    ESP_LOGW(TAG, "WHO_AM_I = 0x%02X (expected 0x%02X, tiếp tục cấu hình...)",
             id, ICM20602_WHO_AM_I_VAL);
  }

  write_reg(imu, REG_PWR_MGMT_2, 0x00); /* bật accel + gyro */
  write_reg(imu, REG_SMPLRT_DIV, 0);    /* 1kHz */
  write_reg(imu, REG_CONFIG, GYRO_DLPF_CFG);
  write_reg(imu, REG_GYRO_CONFIG, 0x18);  /* ±2000dps */
  write_reg(imu, REG_ACCEL_CONFIG, 0x10); /* ±8g */
  write_reg(imu, REG_ACCEL_CONFIG2, ACCEL_DLPF_CFG);
  vTaskDelay(pdMS_TO_TICKS(50));

  ESP_LOGI(TAG, "ICM20602 OK");
  return ESP_OK;
}

esp_err_t icm20602_read(icm20602_t *imu) {
  uint8_t b[14];
  esp_err_t err = read_regs(imu, REG_ACCEL_XOUT_H, b, sizeof(b));
  if (err != ESP_OK)
    return err;

  int16_t ax = (int16_t)((b[0] << 8) | b[1]);
  int16_t ay = (int16_t)((b[2] << 8) | b[3]);
  int16_t az = (int16_t)((b[4] << 8) | b[5]);
  int16_t t = (int16_t)((b[6] << 8) | b[7]);
  int16_t gx = (int16_t)((b[8] << 8) | b[9]);
  int16_t gy = (int16_t)((b[10] << 8) | b[11]);
  int16_t gz = (int16_t)((b[12] << 8) | b[13]);

  imu->accel.x = ax / ACCEL_LSB_PER_G;
  imu->accel.y = ay / ACCEL_LSB_PER_G;
  imu->accel.z = az / ACCEL_LSB_PER_G;

  imu->gyro.x = gx / GYRO_LSB_PER_DPS - imu->gyro_bias.x;
  imu->gyro.y = gy / GYRO_LSB_PER_DPS - imu->gyro_bias.y;
  imu->gyro.z = gz / GYRO_LSB_PER_DPS - imu->gyro_bias.z;

  imu->temperature = t / 326.8f + 25.0f;
  return ESP_OK;
}

esp_err_t icm20602_calibrate_gyro(icm20602_t *imu, int samples) {
  vec3f_t sum = {0, 0, 0};
  imu->gyro_bias = (vec3f_t){0, 0, 0};

  for (int i = 0; i < samples; i++) {
    esp_err_t err = icm20602_read(imu);
    if (err != ESP_OK)
      return err;
    sum.x += imu->gyro.x;
    sum.y += imu->gyro.y;
    sum.z += imu->gyro.z;
    vTaskDelay(pdMS_TO_TICKS(2));
  }
  imu->gyro_bias.x = sum.x / samples;
  imu->gyro_bias.y = sum.y / samples;
  imu->gyro_bias.z = sum.z / samples;
  ESP_LOGI(TAG, "gyro bias: %.3f %.3f %.3f dps", imu->gyro_bias.x,
           imu->gyro_bias.y, imu->gyro_bias.z);
  return ESP_OK;
}

esp_err_t icm20602_calibrate_accel(icm20602_t *imu, int samples) {
  vec3f_t sum = {0, 0, 0};
  imu->accel_bias = (vec3f_t){0, 0, 0};
  for (int i = 0; i < samples; i++) {
    esp_err_t err = icm20602_read(imu);
    if (err != ESP_OK)
      return err;
    sum.x += imu->accel.x;
    sum.y += imu->accel.y;
    sum.z += imu->accel.z;
    vTaskDelay(pdMS_TO_TICKS(2));
  }
  imu->accel_bias.x = sum.x / samples;
  imu->accel_bias.y = sum.y / samples;
  imu->accel_bias.z = sum.z / samples;
  ESP_LOGI(TAG, "accel bias: %.3f %.3f %.3f dps", imu->accel_bias.x,
           imu->accel_bias.y, imu->accel_bias.z);
  return ESP_OK;
}
