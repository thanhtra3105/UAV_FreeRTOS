#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "driver/i2c_master.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Địa chỉ I2C 7-bit cố định của QMC5883L.
 * (0x3C/0x3D là địa chỉ 8-bit của HMC5883L - 7-bit là 0x1E - chứ không phải QMC5883L) */
#define QMC5883_ADDR_DEFAULT  0x0D

typedef enum {
    QMC5883_RANGE_2G = 0,   /* 12000 LSB/gauss, phân giải tốt, dễ bão hòa gần nam châm */
    QMC5883_RANGE_8G = 1,   /*  3000 LSB/gauss */
} qmc5883_range_t;

typedef enum {
    QMC5883_ODR_10HZ = 0,
    QMC5883_ODR_50HZ,
    QMC5883_ODR_100HZ,
    QMC5883_ODR_200HZ,
} qmc5883_odr_t;

/* Oversample ratio: càng cao càng ít nhiễu */
typedef enum {
    QMC5883_OSR_512 = 0,
    QMC5883_OSR_256,
    QMC5883_OSR_128,
    QMC5883_OSR_64,
} qmc5883_osr_t;

typedef struct {
    i2c_master_bus_handle_t bus;   /* bus I2C đã tạo sẵn */
    uint8_t  addr;                 /* 0 -> 0x0D */
    uint32_t scl_speed_hz;         /* 0 -> 400 kHz */
    qmc5883_range_t range;
    qmc5883_odr_t   odr;
    qmc5883_osr_t   osr;
} qmc5883_config_t;

typedef struct {
    int16_t x, y, z;
    bool ready;      /* cờ DRDY: có mẫu mới kể từ lần đọc trước */
    bool overflow;   /* cờ OVL: từ trường vượt thang đo -> dữ liệu không tin cậy */
} qmc5883_raw_t;

typedef struct {
    float x, y, z;   /* µT, đã trừ offset và nhân hệ số (nếu đã hiệu chuẩn) */
    bool overflow;
} qmc5883_data_t;

typedef struct qmc5883_dev *qmc5883_handle_t;

/* Chỉ kiểm tra thiết bị có ACK ở địa chỉ addr hay không (không cần tạo handle) */
esp_err_t qmc5883_probe(i2c_master_bus_handle_t bus, uint8_t addr);

esp_err_t qmc5883_init(const qmc5883_config_t *cfg, qmc5883_handle_t *out);
esp_err_t qmc5883_deinit(qmc5883_handle_t h);
esp_err_t qmc5883_standby(qmc5883_handle_t h, bool standby);

esp_err_t qmc5883_read_raw(qmc5883_handle_t h, qmc5883_raw_t *raw);
esp_err_t qmc5883_read(qmc5883_handle_t h, qmc5883_data_t *data);

/* ---- Hiệu chuẩn hard-iron / soft-iron (phương pháp min/max) ----
 * cal_begin -> gọi cal_update đều đặn (~100 Hz) trong lúc XOAY cảm biến đủ mọi hướng
 * -> cal_finish tính offset + hệ số rồi áp dụng cho các lần qmc5883_read sau đó. */
typedef struct {
    float min[3], max[3];
    uint32_t samples;
} qmc5883_cal_t;

void      qmc5883_cal_begin(qmc5883_cal_t *cal);
esp_err_t qmc5883_cal_update(qmc5883_handle_t h, qmc5883_cal_t *cal);
esp_err_t qmc5883_cal_finish(qmc5883_handle_t h, const qmc5883_cal_t *cal);   /* ESP_ERR_INVALID_STATE nếu xoay chưa đủ */

void qmc5883_set_calibration(qmc5883_handle_t h, const float offset[3], const float scale[3]);
void qmc5883_get_calibration(qmc5883_handle_t h, float offset[3], float scale[3]);

/* ---- Heading có bù nghiêng ----
 * m: từ trường (µT), a: gia tốc kế (g) khi đứng yên, cả hai trong CÙNG hệ trục phải-thuận
 *    với Z hướng lên khi đặt phẳng (az ≈ +1 g).
 * front: vector (trong hệ trục đó) chỉ về phía đầu thiết bị, ví dụ {0,1,0} nếu trục Y hướng tới trước.
 * Trả về góc 0..360 độ so với Bắc từ, quay thuận chiều kim đồng hồ (Đông = 90).
 * Trả về NAN nếu từ trường song song với gia tốc (không xác định được hướng). */
float qmc5883_heading_deg(const float m[3], const float a[3], const float front[3]);

void qmc5883_calibration_process(qmc5883_data_t *mag_data, qmc5883_handle_t qmc);
#ifdef __cplusplus
}
#endif
