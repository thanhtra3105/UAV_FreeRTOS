#include <math.h>
#include <stdlib.h>
#include "qmc5883.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "qmc5883";

#define REG_DATA_X_LSB   0x00   /* X_L, X_H, Y_L, Y_H, Z_L, Z_H, rồi STATUS (0x06) */
#define REG_STATUS       0x06
#define REG_CTRL1        0x09   /* [7:6] OSR, [5:4] RNG, [3:2] ODR, [1:0] MODE */
#define REG_CTRL2        0x0A   /* bit7 = soft reset */
#define REG_SETRESET     0x0B   /* khuyến nghị 0x01 */
#define REG_CHIP_ID      0x0D   /* QMC5883L trả 0xFF */

#define STATUS_DRDY      0x01
#define STATUS_OVL       0x02

#define MODE_CONTINUOUS  0x01
#define CHIP_ID_EXPECTED 0xFF
#define I2C_TIMEOUT_MS   100
#define CAL_MIN_SPAN_UT  30.0f   /* mỗi trục phải quét ít nhất ngần này µT */

struct qmc5883_dev {
    i2c_master_dev_handle_t dev;
    uint8_t ctrl1;
    float ut_per_lsb;
    float offset[3];
    float scale[3];
};

#define CHECK(x) do { esp_err_t _e = (x); if (_e != ESP_OK) return _e; } while (0)

static esp_err_t write_reg(qmc5883_handle_t h, uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = {reg, val};
    return i2c_master_transmit(h->dev, buf, sizeof(buf), I2C_TIMEOUT_MS);
}

static esp_err_t read_regs(qmc5883_handle_t h, uint8_t reg, uint8_t *buf, size_t len)
{
    return i2c_master_transmit_receive(h->dev, &reg, 1, buf, len, I2C_TIMEOUT_MS);
}

esp_err_t qmc5883_probe(i2c_master_bus_handle_t bus, uint8_t addr)
{
    if (!bus) return ESP_ERR_INVALID_ARG;
    return i2c_master_probe(bus, addr, 50);
}

esp_err_t qmc5883_init(const qmc5883_config_t *cfg, qmc5883_handle_t *out)
{
    if (!cfg || !cfg->bus || !out) return ESP_ERR_INVALID_ARG;
    if (cfg->range > QMC5883_RANGE_8G || cfg->odr > QMC5883_ODR_200HZ || cfg->osr > QMC5883_OSR_64)
        return ESP_ERR_INVALID_ARG;

    qmc5883_handle_t h = calloc(1, sizeof(*h));
    if (!h) return ESP_ERR_NO_MEM;
    h->scale[0] = h->scale[1] = h->scale[2] = 1.0f;
    h->ut_per_lsb = (cfg->range == QMC5883_RANGE_2G) ? (100.0f / 12000.0f) : (100.0f / 3000.0f);   /* 1 gauss = 100 µT */
    h->ctrl1 = (uint8_t)((cfg->osr << 6) | (cfg->range << 4) | (cfg->odr << 2) | MODE_CONTINUOUS);

    const uint8_t addr = cfg->addr ? cfg->addr : QMC5883_ADDR_DEFAULT;
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = addr,
        .scl_speed_hz    = cfg->scl_speed_hz ? cfg->scl_speed_hz : 400000,
    };
    esp_err_t err = i2c_master_bus_add_device(cfg->bus, &dev_cfg, &h->dev);
    if (err != ESP_OK) goto fail_free;

    uint8_t id = 0;
    err = read_regs(h, REG_CHIP_ID, &id, 1);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Không đọc được chip ID ở 0x%02X (%s)", addr, esp_err_to_name(err));
        goto fail_dev;
    }
    if (id != CHIP_ID_EXPECTED) {
        /* Chỉ cảnh báo: một số clone trả giá trị khác */
        ESP_LOGW(TAG, "Chip ID = 0x%02X (QMC5883L thường trả 0xFF). Kiểm tra địa chỉ 0x%02X; "
                      "HMC5883L ở 0x1E và QMC5883P ở 0x2C dùng thanh ghi khác, driver này không chạy được", id, addr);
    }

    if ((err = write_reg(h, REG_CTRL2, 0x80)) != ESP_OK) goto fail_dev;     /* soft reset */
    vTaskDelay(pdMS_TO_TICKS(10));
    if ((err = write_reg(h, REG_SETRESET, 0x01)) != ESP_OK) goto fail_dev;
    if ((err = write_reg(h, REG_CTRL1, h->ctrl1)) != ESP_OK) goto fail_dev;
    vTaskDelay(pdMS_TO_TICKS(10));

    *out = h;
    ESP_LOGI(TAG, "Khởi tạo QMC5883 thành công (addr 0x%02X, chip ID 0x%02X)", addr, id);
    return ESP_OK;

fail_dev:
    i2c_master_bus_rm_device(h->dev);
fail_free:
    free(h);
    return err;
}

esp_err_t qmc5883_standby(qmc5883_handle_t h, bool standby)
{
    if (!h) return ESP_ERR_INVALID_ARG;
    uint8_t v = standby ? (uint8_t)(h->ctrl1 & ~0x03) : h->ctrl1;
    return write_reg(h, REG_CTRL1, v);
}

esp_err_t qmc5883_deinit(qmc5883_handle_t h)
{
    if (!h) return ESP_ERR_INVALID_ARG;
    qmc5883_standby(h, true);
    esp_err_t err = i2c_master_bus_rm_device(h->dev);
    free(h);
    return err;
}

esp_err_t qmc5883_read_raw(qmc5883_handle_t h, qmc5883_raw_t *raw)
{
    if (!h || !raw) return ESP_ERR_INVALID_ARG;
    uint8_t b[7];
    CHECK(read_regs(h, REG_DATA_X_LSB, b, sizeof(b)));
    raw->x = (int16_t)((b[1] << 8) | b[0]);     /* little-endian: LSB trước */
    raw->y = (int16_t)((b[3] << 8) | b[2]);
    raw->z = (int16_t)((b[5] << 8) | b[4]);
    raw->ready    = (b[6] & STATUS_DRDY) != 0;
    raw->overflow = (b[6] & STATUS_OVL) != 0;
    return ESP_OK;
}

/* Đọc µT chưa áp dụng hiệu chuẩn */
static esp_err_t read_ut_uncal(qmc5883_handle_t h, float v[3], bool *overflow)
{
    qmc5883_raw_t r;
    CHECK(qmc5883_read_raw(h, &r));
    v[0] = r.x * h->ut_per_lsb;
    v[1] = r.y * h->ut_per_lsb;
    v[2] = r.z * h->ut_per_lsb;
    if (overflow) *overflow = r.overflow;
    return ESP_OK;
}

esp_err_t qmc5883_read(qmc5883_handle_t h, qmc5883_data_t *d)
{
    if (!h || !d) return ESP_ERR_INVALID_ARG;
    float v[3];
    CHECK(read_ut_uncal(h, v, &d->overflow));
    d->x = (v[0] - h->offset[0]) * h->scale[0];
    d->y = (v[1] - h->offset[1]) * h->scale[1];
    d->z = (v[2] - h->offset[2]) * h->scale[2];
    return ESP_OK;
}

/* ------------------------------ Hiệu chuẩn ------------------------------ */

void qmc5883_cal_begin(qmc5883_cal_t *cal)
{
    if (!cal) return;
    for (int i = 0; i < 3; i++) { cal->min[i] = 1e9f; cal->max[i] = -1e9f; }
    cal->samples = 0;
}

esp_err_t qmc5883_cal_update(qmc5883_handle_t h, qmc5883_cal_t *cal)
{
    if (!h || !cal) return ESP_ERR_INVALID_ARG;
    float v[3];
    bool ovf = false;
    CHECK(read_ut_uncal(h, v, &ovf));
    if (ovf) return ESP_OK;               /* bỏ mẫu bão hòa */
    for (int i = 0; i < 3; i++) {
        if (v[i] < cal->min[i]) cal->min[i] = v[i];
        if (v[i] > cal->max[i]) cal->max[i] = v[i];
    }
    cal->samples++;
    return ESP_OK;
}

esp_err_t qmc5883_cal_finish(qmc5883_handle_t h, const qmc5883_cal_t *cal)
{
    if (!h || !cal || cal->samples < 10) return ESP_ERR_INVALID_ARG;

    float offset[3], half[3];
    bool valid[3];
    for (int i = 0; i < 3; i++) {
        offset[i] = (cal->max[i] + cal->min[i]) * 0.5f;     /* hard-iron */
        half[i]   = (cal->max[i] - cal->min[i]) * 0.5f;
        valid[i]  = (2.0f * half[i]) >= CAL_MIN_SPAN_UT;
    }
    if (!valid[0] || !valid[1]) {
        ESP_LOGW(TAG, "Hiệu chuẩn thất bại: trục X/Y quét quá hẹp (%.0f, %.0f µT)", 2 * half[0], 2 * half[1]);
        return ESP_ERR_INVALID_STATE;
    }

    /* Soft-iron đơn giản: co giãn từng trục về cùng bán kính trung bình.
     * Nếu trục Z gần như không đổi (chỉ xoay trong mặt phẳng ngang) thì để nguyên Z. */
    float sum = 0; int n = 0;
    for (int i = 0; i < 3; i++) if (valid[i]) { sum += half[i]; n++; }
    const float avg = sum / n;

    float scale[3];
    for (int i = 0; i < 3; i++) scale[i] = valid[i] ? (avg / half[i]) : 1.0f;
    if (!valid[2]) {
        offset[2] = 0.0f;
        ESP_LOGW(TAG, "Trục Z gần như không đổi (%.0f µT): chỉ hiệu chuẩn X/Y, nên xoay đủ 3 chiều để bù nghiêng chính xác", 2 * half[2]);
    }

    qmc5883_set_calibration(h, offset, scale);
    ESP_LOGI(TAG, "Hiệu chuẩn xong (%u mẫu): offset = {%.2f, %.2f, %.2f} µT, scale = {%.3f, %.3f, %.3f}",
             (unsigned)cal->samples, offset[0], offset[1], offset[2], scale[0], scale[1], scale[2]);
    return ESP_OK;
}

void qmc5883_set_calibration(qmc5883_handle_t h, const float offset[3], const float scale[3])
{
    if (!h) return;
    for (int i = 0; i < 3; i++) {
        h->offset[i] = offset ? offset[i] : 0.0f;
        h->scale[i]  = scale  ? scale[i]  : 1.0f;
    }
}

void qmc5883_get_calibration(qmc5883_handle_t h, float offset[3], float scale[3])
{
    if (!h) return;
    for (int i = 0; i < 3; i++) {
        if (offset) offset[i] = h->offset[i];
        if (scale)  scale[i]  = h->scale[i];
    }
}

/* ------------------------------ Heading ------------------------------ */

static void cross3(const float a[3], const float b[3], float out[3])
{
    out[0] = a[1] * b[2] - a[2] * b[1];
    out[1] = a[2] * b[0] - a[0] * b[2];
    out[2] = a[0] * b[1] - a[1] * b[0];
}

static float dot3(const float a[3], const float b[3])
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

static bool normalize3(float v[3])
{
    float n = sqrtf(dot3(v, v));
    if (n < 1e-6f) return false;
    v[0] /= n; v[1] /= n; v[2] /= n;
    return true;
}

float qmc5883_heading_deg(const float m[3], const float a[3], const float front[3])
{
    /* E = m x a chỉ về hướng Đông, N = a x E chỉ về hướng Bắc (cả hai nằm trong mặt phẳng ngang).
     * Phương pháp này tự bù nghiêng vì a luôn vuông góc mặt phẳng ngang. */
    float east[3], north[3];
    cross3(m, a, east);
    if (!normalize3(east)) return NAN;
    cross3(a, east, north);
    if (!normalize3(north)) return NAN;

    float h = atan2f(dot3(east, front), dot3(north, front)) * 57.2957795f;
    if (h < 0) h += 360.0f;
    return h;
}

void qmc5883_calibration_process(qmc5883_data_t *mag_data, qmc5883_handle_t qmc)
{
    qmc5883_cal_t cal;

    printf("\n");
    printf("========================================\n");
    printf("   QMC5883 CALIBRATION START\n");
    printf("========================================\n");
    printf("Xoay QMC5883 theo DU 3 CHIEU trong 5 giay.\n");
    printf("Hay xoay cham va xoay day du cac huong.\n");
    printf("========================================\n");

    qmc5883_cal_begin(&cal);

    TickType_t cal_start = xTaskGetTickCount();

    const TickType_t cal_duration = pdMS_TO_TICKS(25000);   // 25s

    while ((xTaskGetTickCount() - cal_start) < cal_duration)
    {
        esp_err_t err = qmc5883_cal_update(qmc, &cal);

        if (err != ESP_OK)
        {
            ESP_LOGW("COMPASS",
                     "Calibration update error: %s",
                     esp_err_to_name(err));
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }

    printf("\n");
    printf("===== CALIBRATION RANGE =====\n");

    printf("X: min = %.2f, max = %.2f, span = %.2f uT\n",
           cal.min[0],
           cal.max[0],
           cal.max[0] - cal.min[0]);

    printf("Y: min = %.2f, max = %.2f, span = %.2f uT\n",
           cal.min[1],
           cal.max[1],
           cal.max[1] - cal.min[1]);

    printf("Z: min = %.2f, max = %.2f, span = %.2f uT\n",
           cal.min[2],
           cal.max[2],
           cal.max[2] - cal.min[2]);

    printf("Samples = %u\n", (unsigned)cal.samples);

    esp_err_t cal_err = qmc5883_cal_finish(qmc, &cal);

    if (cal_err == ESP_OK)
    {
        float offset[3];
        float scale[3];

        qmc5883_get_calibration(qmc, offset, scale);

        printf("\n");
        printf("========================================\n");
        printf("     QMC5883 CALIBRATION SUCCESS\n");
        printf("========================================\n");

        printf("OFFSET:\n");
        printf("X = %.3f uT\n", offset[0]);
        printf("Y = %.3f uT\n", offset[1]);
        printf("Z = %.3f uT\n", offset[2]);

        printf("\nSCALE:\n");
        printf("X = %.5f\n", scale[0]);
        printf("Y = %.5f\n", scale[1]);
        printf("Z = %.5f\n", scale[2]);

        printf("========================================\n");
    }
    else
    {
        printf("\n");
        printf("========================================\n");
        printf("     QMC5883 CALIBRATION FAILED\n");
        printf("========================================\n");
        printf("Error: %s\n", esp_err_to_name(cal_err));
        printf("Hay dam bao ban da xoay QMC5883 du cac huong.\n");
        printf("========================================\n");
    }
}
