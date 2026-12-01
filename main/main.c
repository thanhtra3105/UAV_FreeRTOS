/*
 * ESP32-C3 flight controller (ESP-IDF >= 5.1) - Điều khiển thủ công
 *
 * Kiến trúc FreeRTOS đầy đủ 7 cơ chế:
 *  1. Tasks (4 tasks phân tầng ưu tiên 1..5):
 *     - control_task (Prio 5, 400 Hz): Đọc IMU (SPI2), Kalman 1D, Cascade PID,
 * PWM
 *     - nrf_task     (Prio 4, Event):  Nhận lệnh RC (SPI2), gửi ACK payload
 * telemetry
 *     - mag_task     (Prio 2, 50 Hz):  Đọc la bàn QMC5883 (I2C0)
 *     - monitor_task (Prio 1, 5 Hz):   Giám sát Event Group, Telemetry & Log
 *  2. Task Notifications: GPTimer 400Hz ISR -> vTaskNotifyGiveFromISR(h_ctrl)
 *  3. Mutexes: xMutex_SPI (bảo vệ SPI2 chung ICM20602 + nRF24), xMutex_I2C (bảo
 * vệ I2C0)
 *  4. Binary Semaphore: xSem_NRF_IRQ (đồng bộ ngắt IRQ_NRF với nrf_task,
 * fallback 2ms)
 *  5. Queues: q_rc (Mailbox 1), q_mag (Mailbox 1), q_telem (FIFO 4)
 *  6. Event Groups: xEvent_Status (BIT_IMU_OK, BIT_RC_CONNECTED, BIT_ARMED,
 * BIT_FAILSAFE)
 *  7. Software Timers: xTimer_Failsafe (One-shot 500ms), xTimer_LED
 * (Auto-reload 100ms)
 *
 * !!! TUNE & TEST KHÔNG CÓ CÁNH QUẠT TRƯỚC. Dấu mixer/trục phải kiểm tra trên
 * bàn. !!!
 */
#include "driver/gpio.h"
#include "driver/gptimer.h"
#include "driver/i2c_master.h"
#include "driver/spi_master.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "freertos/timers.h"
#include <math.h>
#include <string.h>

#include "icm20602.h"
#include "kalman.h" /* file kalman.c/h của bạn, dùng nguyên */
#include "motor_pwm.h"
#include "nrf24.h"
#include "pid_controller.h"
#include "pins.h"
#include "qmc5883.h"

static const char *TAG = "fc";

/* ------------------------------------------------------------------ */
/*  Gói tin: PHẢI khớp struct bên tay cầm                              */
/* ------------------------------------------------------------------ */
typedef struct __attribute__((packed))
{
  uint16_t trucX; /* Roll  */
  uint16_t trucY; /* Pitch */
  uint16_t trucZ; /* Yaw   */
  uint8_t trai;
  uint8_t phai;
  uint8_t len;
  uint8_t xuong;
  uint8_t batquathut;
  uint8_t nut1; /* 0 = Angle mode, != 0 = Acro mode */
  uint8_t nut2;
  uint16_t chinhtocdoquat; /* Throttle */
} rc_packet_t;

typedef struct __attribute__((packed))
{
  int32_t lat;
  int32_t lon;
  float x; /* Roll (deg) */
  float y; /* Pitch (deg) */
  float alt;
  float target_x; /* 1.0f = Armed, 0.0f = Disarm */
  float target_y;
  float battery;
} telem_packet_t;

_Static_assert(sizeof(rc_packet_t) == 15, "rc_packet_t must be 15 bytes");
_Static_assert(sizeof(telem_packet_t) == 32,
               "telem_packet_t must fit 32-byte ACK payload");

/* Dải giá trị gửi từ tay cầm:
 * - trucX/Y/Z: 0..100 (tâm 50)
 * - chinhtocdoquat: 1000..1800 (map sang 1000..2000 us) */
#define RC_STICK_MIN 0.0f
#define RC_STICK_MAX 100.0f
#define RC_THROTTLE_MIN 1000.0f
#define RC_THROTTLE_MAX 1800.0f

typedef struct
{
  rc_packet_t pkt;
  int64_t t_us;
} rc_stamped_t;

static const uint8_t
    __attribute__((unused)) NRF_ADDR[5] = {'0', '0', '0', '0', '1'};

/* ------------------------------------------------------------------ */
/*  Tham số                                                            */
/* ------------------------------------------------------------------ */
#define LOOP_HZ 400
#define LOOP_PERIOD_US (1000000 / LOOP_HZ)
#define RC_TIMEOUT_US 1000000
#define MOTOR_IDLE_US 1050
#define MAX_ANGLE_DEG 10.0f
#define MAX_RATE_DPS 400.0f
#define MAX_YAW_RATE_DPS 200.0f
#define MAG_CALIB_ON_BOOT 0
#define IMU_CALIB_ON_BOOT 0
#define ESC_CALIB_ON_BOOT \
  0 /* Đặt 1 để calib ESC bằng tay cầm (THÁO CÁNH QUẠT!), xong đặt lại 0 */
// #define ESC_CALIB_ON_BOOT 0 /* Đặt 1 để calib ESC bằng tay cầm (THÁO CÁNH
// QUẠT!), xong đặt lại 0 */

static inline float clampf(float v, float lo, float hi)
{
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}

#define PID_RATE_OUT_MAX 300.0f

static PIDController_t rate_roll;
static PIDController_t rate_pitch;
static PIDController_t rate_yaw;
static const float ANGLE_KP = 5.0f; /* (deg) -> (dps) */

/* ------------------------------------------------------------------ */
/*  Event Group Bits & FreeRTOS Objects                                */
/* ------------------------------------------------------------------ */
#define BIT_IMU_OK (1 << 0)
#define BIT_RC_CONNECTED (1 << 1)
#define BIT_ARMED (1 << 2)
#define BIT_FAILSAFE (1 << 3)

#define FAILSAFE_TIMEOUT_MS 500
#define LED_TIMER_PERIOD_MS 100

static icm20602_t imu;
static qmc5883_handle_t mag;
static nrf24_t nrf;

static QueueHandle_t q_rc;             /* Mailbox (len 1): rc_stamped_t */
static QueueHandle_t q_mag;            /* Mailbox (len 1): qmc5883_t */
static QueueHandle_t q_telem;          /* FIFO (len 4): telem_packet_t -> monitor_task */
static SemaphoreHandle_t xMutex_SPI;   /* Bảo vệ SPI2 (ICM20602 + nRF24L01) */
static SemaphoreHandle_t xMutex_I2C;   /* Bảo vệ I2C0 (QMC5883) */
static SemaphoreHandle_t xSem_NRF_IRQ; /* Binary Semaphore từ ngắt IRQ nRF24 */
static EventGroupHandle_t
    xEvent_Status;                    /* Trạng thái hệ thống & Arm/Failsafe */
static TimerHandle_t xTimer_Failsafe; /* One-shot 500ms: mất sóng -> Failsafe */
static TimerHandle_t xTimer_LED;      /* Periodic 100ms: nháy LED trạng thái */
static TaskHandle_t h_ctrl;

static volatile float g_roll_deg, g_pitch_deg;
static volatile uint8_t g_armed;

static inline float stick_norm(uint16_t raw) /* -1..1 */
{
  float mid = (RC_STICK_MIN + RC_STICK_MAX) * 0.5f;
  float half = (RC_STICK_MAX - RC_STICK_MIN) * 0.5f;
  float v = (raw - mid) / half;
  if (fabsf(v) < 0.02f)
    v = 0;
  return v > 1.0f ? 1.0f : (v < -1.0f ? -1.0f : v);
}

static inline float
throttle_to_us(uint16_t raw) /* MOTOR_US_MIN..MOTOR_US_MAX */
{
  float t = (raw - RC_THROTTLE_MIN) / (RC_THROTTLE_MAX - RC_THROTTLE_MIN);
  if (t < 0.0f)
    t = 0.0f;
  if (t > 1.0f)
    t = 1.0f;
  return MOTOR_US_MIN + t * (MOTOR_US_MAX - MOTOR_US_MIN);
}

/* ------------------------------------------------------------------ */
/*  Software Timer Callbacks                                           */
/* ------------------------------------------------------------------ */
static void failsafe_timer_cb(TimerHandle_t xTimer)
{
  /* Chỉ ngắt BIT_RC_CONNECTED và bật BIT_FAILSAFE; không tắt BIT_ARMED ngay
   * để control_task tự hạ ga từ từ và vẫn giữ thăng bằng PID khi hạ cánh. */
  xEventGroupClearBits(xEvent_Status, BIT_RC_CONNECTED);
  xEventGroupSetBits(xEvent_Status, BIT_FAILSAFE);
}

static void led_timer_cb(TimerHandle_t xTimer)
{
  static uint8_t tick_cnt = 0;
  static bool led_on = false;

  EventBits_t bits = xEventGroupGetBits(xEvent_Status);
  tick_cnt++;

  if (bits & BIT_FAILSAFE)
  {
    led_on = !led_on; /* Failsafe: nháy nhanh (100ms) */
  }
  else if (bits & BIT_ARMED)
  {
    led_on = true; /* Armed: sáng tĩnh */
  }
  else
  {
    if ((tick_cnt % 5) == 0)
    { /* Disarm: nháy chậm (500ms) */
      led_on = !led_on;
    }
  }

  if (PIN_STATUS_LED != GPIO_NUM_NC)
  {
    gpio_set_level(PIN_STATUS_LED, led_on ? 1 : 0);
  }
}

/* ------------------------------------------------------------------ */
/*  ISRs: GPTimer 400Hz (Task Notification) & nRF24 IRQ (Semaphore)    */
/* ------------------------------------------------------------------ */
static bool IRAM_ATTR on_loop_alarm(gptimer_handle_t t,
                                    const gptimer_alarm_event_data_t *e,
                                    void *ctx)
{
  BaseType_t hp = pdFALSE;
  vTaskNotifyGiveFromISR(h_ctrl, &hp);
  return hp == pdTRUE;
}

static void IRAM_ATTR on_nrf_irq_isr(void *arg)
{
  BaseType_t hp = pdFALSE;
  xSemaphoreGiveFromISR(xSem_NRF_IRQ, &hp);
  portYIELD_FROM_ISR(hp);
}

static inline float wrap_180(float deg)
{
  while (deg > 180.0f)
    deg -= 360.0f;
  while (deg < -180.0f)
    deg += 360.0f;
  return deg;
}

static inline float angle_diff(float target, float current)
{
  return wrap_180(target - current);
}

/* ------------------------------------------------------------------ */
/*  Control task 400Hz (Priority 5 - Cao nhất)                         */
/* ------------------------------------------------------------------ */
static void control_task(void *arg)
{
  int64_t t_prev = esp_timer_get_time();
  bool armed = false;
  bool prev_armed = false;
  uint8_t telem_div = 0;

  /* Yaw estimation (Gyro + QMC5883 Complementary Filter) */
  float yaw = 0.0f;
  float heading_lpf = 0.0f;
  float target_yaw = 0.0f;
  bool yaw_mag_init = false;
  float thr = MOTOR_US_MIN; /* Giữ mức ga cuối để hạ dần khi Failsafe */

  while (1)
  {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    int64_t now = esp_timer_get_time();
    float dt = (now - t_prev) * 1e-6f;
    t_prev = now;
    if (dt < 0.0005f || dt > 0.02f)
      dt = 1.0f / LOOP_HZ;

    /* Chiếm xMutex_SPI đọc IMU rồi trả ngay */
    esp_err_t imu_err = ESP_FAIL;
    if (xSemaphoreTake(xMutex_SPI, pdMS_TO_TICKS(5)) == pdTRUE)
    {
      imu_err = icm20602_read(&imu);
      xSemaphoreGive(xMutex_SPI);
    }
    if (imu_err != ESP_OK)
    {
      continue; /* Bỏ qua mẫu lỗi/trễ SPI, không đột ngột ngắt motor giữa chừng
                 */
    }
    /* ---- Attitude: Kalman 1D (kalman.c của bạn) ---- */
    float ax = imu.accel.x, ay = imu.accel.y, az = imu.accel.z;
    float roll_acc = atan2f(ay, sqrtf(ax * ax + az * az)) * 57.29578f;
    float pitch_acc = -atan2f(ax, sqrtf(ay * ay + az * az)) * 57.29578f;

    /* dấu của gyro so với góc phụ thuộc chiều gắn IMU -> kiểm tra trên bàn */
    Kalman1D_Compute(KalmanAngleRoll, KalmanUncertaintyAngleRoll, imu.gyro.x,
                     roll_acc, dt);
    KalmanAngleRoll = Kalman1DOutput[0];
    KalmanUncertaintyAngleRoll = Kalman1DOutput[1];

    Kalman1D_Compute(KalmanAnglePitch, KalmanUncertaintyAnglePitch, imu.gyro.y,
                     pitch_acc, dt);
    KalmanAnglePitch = Kalman1DOutput[0];
    KalmanUncertaintyAnglePitch = Kalman1DOutput[1];

    g_roll_deg = KalmanAngleRoll;
    g_pitch_deg = KalmanAnglePitch;

    /* ---- Yaw Estimation: Gyro predict + QMC5883 (q_mag) correct ---- */
    yaw = wrap_180(yaw + imu.gyro.z * dt);
    qmc5883_data_t mag_d;
    if (xQueuePeek(q_mag, &mag_d, 0) == pdTRUE && !mag_d.overflow &&
        (fabsf(mag_d.x) + fabsf(mag_d.y)) > 1e-3f)
    {
      float r_rad = KalmanAngleRoll * 0.01745329f;
      float p_rad = KalmanAnglePitch * 0.01745329f;
      float cos_r = cosf(r_rad), sin_r = sinf(r_rad);
      float cos_p = cosf(p_rad), sin_p = sinf(p_rad);
      float xh =
          mag_d.x * cos_p + mag_d.y * sin_r * sin_p + mag_d.z * cos_r * sin_p;
      float yh = mag_d.y * cos_r - mag_d.z * sin_r;
      float heading = atan2f(-yh, xh) * 57.29578f;

      if (!yaw_mag_init)
      {
        heading_lpf = heading;
        yaw = heading;
        target_yaw = heading;
        yaw_mag_init = true;
      }
      else
      {
        heading_lpf =
            wrap_180(heading_lpf + 0.1f * angle_diff(heading, heading_lpf));
        yaw = wrap_180(yaw + 0.01f * angle_diff(heading_lpf, yaw));
      }
    }

    /* ---- RC + Event Group + Failsafe + Arm ---- */
    EventBits_t status = xEventGroupGetBits(xEvent_Status);
    rc_stamped_t rc = {0};
    bool rc_ok = !(status & BIT_FAILSAFE) && (status & BIT_RC_CONNECTED) &&
                 (xQueuePeek(q_rc, &rc, 0) == pdTRUE) &&
                 ((now - rc.t_us) < RC_TIMEOUT_US);

    if (!rc_ok)
    {
      /* Mất sóng khi đang bay: vẫn giữ armed + PID cân bằng và hạ ga từ từ */
      if (armed)
      {
        if (thr > 1200.0f)
        {
          thr -= 12.5f * dt; /* Tương đương giảm ~5 us mỗi 400 ms */
        }
        else
        {
          thr -= 40.0f *
                 dt; /* Dưới 1200 us hạ nhanh hơn để ngắt hẳn khi chạm đất */
        }
        if (thr < MOTOR_IDLE_US)
        {
          thr = MOTOR_US_MIN;
          armed = false;
        }
      }
      else
      {
        thr = MOTOR_US_MIN;
      }
    }
    else
    {
      thr = throttle_to_us(rc.pkt.chinhtocdoquat);
      bool can_arm = (status & BIT_IMU_OK) && (status & BIT_RC_CONNECTED) &&
                     !(status & BIT_FAILSAFE);
      if (can_arm && thr > MOTOR_IDLE_US)
      {
        if (!armed)
        {
          armed = true;
          PID_Reset(&rate_roll);
          PID_Reset(&rate_pitch);
          PID_Reset(&rate_yaw);
        }
      }
      else
      {
        armed = false;
      }
    }

    if (armed != prev_armed)
    {
      if (armed)
        xEventGroupSetBits(xEvent_Status, BIT_ARMED);
      else
        xEventGroupClearBits(xEvent_Status, BIT_ARMED);
      prev_armed = armed;
    }
    g_armed = armed;

    float sr = rc_ok ? stick_norm(rc.pkt.trucX) : 0.0f;
    float sp = rc_ok ? stick_norm(rc.pkt.trucY) : 0.0f;
    float sy = rc_ok ? stick_norm(rc.pkt.trucZ) : 0.0f;
    float target_roll = -sr * MAX_ANGLE_DEG;
    float target_pitch = -sp * MAX_ANGLE_DEG;

    /* Đẩy telemetry về monitor_task ở tần suất 20 Hz (non-blocking) */
    if (++telem_div >= 20)
    {
      telem_div = 0;
      telem_packet_t tm = {
          .lat = 0,
          .lon = 0,
          .x = KalmanAngleRoll,
          .y = KalmanAnglePitch,
          .alt = 0.0f,
          .target_x = target_roll,
          .target_y = target_pitch,
          .battery = 0.0f,
      };
      xQueueSend(q_telem, &tm, 0);
    }

    /* ---- Cascade PID (Angle P -> Rate PID cho cả Roll, Pitch, Yaw) ---- */
    float roll_rate_sp = ANGLE_KP * (target_roll - KalmanAngleRoll);
    float pitch_rate_sp = ANGLE_KP * (target_pitch - KalmanAnglePitch);

    if (thr > MOTOR_IDLE_US)
    {
      if (fabsf(sy) > 0.1f) /* deadzone ~10% (45..55 trên thang 0..100) */
      {
        target_yaw = wrap_180(target_yaw + sy * 60.0f * dt);
      }
    }
    else
    {
      target_yaw = yaw;
    }
    float yaw_rate_sp = ANGLE_KP * angle_diff(target_yaw, yaw);
    if (yaw_rate_sp > MAX_YAW_RATE_DPS)
      yaw_rate_sp = MAX_YAW_RATE_DPS;
    if (yaw_rate_sp < -MAX_YAW_RATE_DPS)
      yaw_rate_sp = -MAX_YAW_RATE_DPS;

    if (!armed || thr < MOTOR_IDLE_US + 20)
    { /* Disarm / throttle thấp: reset PID liên tục cho thành phần I = 0 */
      PID_Reset(&rate_roll);
      PID_Reset(&rate_pitch);
      PID_Reset(&rate_yaw);
    }

    float u_roll =
        clampf(PID_Calculate(&rate_roll, roll_rate_sp - imu.gyro.x, dt),
               -PID_RATE_OUT_MAX, PID_RATE_OUT_MAX);
    float u_pitch =
        clampf(PID_Calculate(&rate_pitch, pitch_rate_sp - imu.gyro.y, dt),
               -PID_RATE_OUT_MAX, PID_RATE_OUT_MAX);
    float u_yaw = clampf(PID_Calculate(&rate_yaw, yaw_rate_sp - imu.gyro.z, dt),
                         -PID_RATE_OUT_MAX, PID_RATE_OUT_MAX);
    // float u_roll = 0.0f, u_pitch = 0.0f, u_yaw = 0.0f;

    /* ---- Mixer quad-X (VÍ DỤ: kiểm tra vị trí/chiều quay motor của bạn) ----
     */
    float m[MOTOR_COUNT];
    m[0] = thr - u_roll - u_pitch - u_yaw; /* front-right */
    m[1] = thr - u_roll + u_pitch + u_yaw; /* rear-right  */
    m[2] = thr + u_roll + u_pitch - u_yaw; /* rear-left   */
    m[3] = thr + u_roll - u_pitch + u_yaw; /* front-left  */
    // ESP_LOGI(TAG, "MOTOR: %.0f %.0f %.0f %.0f", m[0], m[1], m[2], m[3]);
    static uint8_t log_cnt = 0;

    uint16_t out[MOTOR_COUNT];
    if (!armed || thr <= MOTOR_IDLE_US)
    {
      for (int i = 0; i < MOTOR_COUNT; i++)
        out[i] = 1000; /* Tắt motor khi disarm hoặc ga <= 1050 */
    }
    else
    {
      for (int i = 0; i < MOTOR_COUNT; i++)
      {
        if (m[i] < MOTOR_IDLE_US)
          m[i] = MOTOR_IDLE_US; /* Đang bay: giữ tối thiểu idle, không tắt cánh giữa chừng */
        if (m[i] > MOTOR_US_MAX)
          m[i] = MOTOR_US_MAX;
        out[i] = (uint16_t)m[i];
      }
    }
    motor_pwm_write_all_us(out);
    // if (++log_cnt >= 40)
    // { /* 10 Hz */
    //   log_cnt = 0;
    //   ESP_LOGI(TAG, "rc:%d arm:%d thr:%.0f M:%u %u %u %u",
    //            rc_ok, armed, thr, out[0], out[1], out[2], out[3]);
    // }
  }
}

/* ------------------------------------------------------------------ */
/*  nRF24 RX task (Priority 4 - Event-driven qua xSem_NRF_IRQ)         */
/* ------------------------------------------------------------------ */
static void nrf_task(void *arg)
{
  telem_packet_t tm = {0};
  if (xSemaphoreTake(xMutex_SPI, pdMS_TO_TICKS(10)) == pdTRUE)
  {
    nrf24_write_ack_payload(&nrf, 0, (uint8_t *)&tm, sizeof(tm));
    xSemaphoreGive(xMutex_SPI);
  }

  while (1)
  {
    /* Chờ Binary Semaphore từ ISR IRQ (2ms nếu không nối IRQ, 20ms dự phòng nếu có IRQ) */
    xSemaphoreTake(xSem_NRF_IRQ,
                   (PIN_NRF_IRQ != GPIO_NUM_NC) ? pdMS_TO_TICKS(20)
                                                : pdMS_TO_TICKS(2));

    bool got_valid_rc = false;
    rc_stamped_t rc = {0};

    /* Nguyên tắc vàng: chiếm xMutex_SPI chỉ để đọc/ghi FIFO rồi trả ngay.
     * Giới hạn tối đa 8 gói/lần để không giữ CPU quá lâu gây Task Watchdog. */
    if (xSemaphoreTake(xMutex_SPI, pdMS_TO_TICKS(5)) == pdTRUE)
    {
      int max_pkts = 8;
      while (max_pkts-- > 0 && nrf24_available(&nrf))
      {
        uint8_t len = nrf24_get_payload_size(&nrf);
        if (len == sizeof(rc_packet_t))
        {
          nrf24_read(&nrf, (uint8_t *)&rc.pkt, len);
          rc.t_us = esp_timer_get_time();
          xQueueOverwrite(q_rc, &rc);
          got_valid_rc = true;

          tm.x = g_roll_deg;
          tm.y = g_pitch_deg;
          tm.target_x = g_armed ? 1.0f : 0.0f;
          nrf24_write_ack_payload(&nrf, 0, (uint8_t *)&tm, sizeof(tm));
        }
        else if (len > 0)
        {
          uint8_t dump[32];
          nrf24_read(&nrf, dump, len); /* sai kích thước -> bỏ */
        }
      }
      xSemaphoreGive(xMutex_SPI);
    }

    if (got_valid_rc)
    {
      xTimerReset(xTimer_Failsafe, 0);
      EventBits_t bits = xEventGroupGetBits(xEvent_Status);
      if ((bits & BIT_FAILSAFE) || !(bits & BIT_RC_CONNECTED))
      {
        xEventGroupClearBits(xEvent_Status, BIT_FAILSAFE);
        xEventGroupSetBits(xEvent_Status, BIT_RC_CONNECTED);
      }
    }
  }
}

/* ------------------------------------------------------------------ */
/*  Mag task 50Hz (Priority 2 - bảo vệ I2C bằng xMutex_I2C)            */
/* ------------------------------------------------------------------ */
static void mag_task(void *arg)
{
  qmc5883_data_t mag_data = {0};
  while (1)
  {
    if (xSemaphoreTake(xMutex_I2C, pdMS_TO_TICKS(10)) == pdTRUE)
    {
      if (qmc5883_read(mag, &mag_data) == ESP_OK)
      {
        xQueueOverwrite(q_mag, &mag_data);
        // ESP_LOGI(TAG, "Mag: X=%.1f Y=%.1f Z=%.1f", mag_data.x, mag_data.y,
        // mag_data.z);
      }
      xSemaphoreGive(xMutex_I2C);
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

/* ------------------------------------------------------------------ */
/*  System Monitor task 5Hz (Priority 1 - Thấp nhất)                   */
/* ------------------------------------------------------------------ */
static void monitor_task(void *arg)
{
  telem_packet_t tm = {0};
  qmc5883_data_t m = {0};
  uint8_t log_div = 0;

  while (1)
  {
    /* Rút hết các mẫu mới nhất từ q_telem */
    while (xQueueReceive(q_telem, &tm, 0) == pdTRUE)
    {
    }
    xQueuePeek(q_mag, &m, 0);

    if (++log_div >=
        5)
    { /* In log mỗi 1 giây (5 x 200ms) để không nghẽn UART */
      log_div = 0;
      EventBits_t bits = xEventGroupGetBits(xEvent_Status);
      float heading = atan2f(m.y, m.x) * 57.29578f;
      if (heading < 0)
        heading += 360.0f;

      ESP_LOGI(TAG,
               "STAT[IMU:%d RC:%d ARM:%d FS:%d] R:%.1f P:%.1f TR:%.1f TP:%.1f Hdg:%.1f",
               !!(bits & BIT_IMU_OK), !!(bits & BIT_RC_CONNECTED),
               !!(bits & BIT_ARMED), !!(bits & BIT_FAILSAFE), tm.x, tm.y,
               tm.target_x, tm.target_y, heading);
    }
    vTaskDelay(pdMS_TO_TICKS(200));
  }
}

/* ------------------------------------------------------------------ */
/*  Calib ESC bằng throttle tay cầm (Passthrough 1000..2000 us)        */
/* ------------------------------------------------------------------ */
static void __attribute__((unused)) esc_calibrate_by_rc(void)
{
  ESP_LOGW(TAG, "=== CHE DO CALIB ESC BANG TAY CAM (THAO HET CANH QUAT!) ===");
  ESP_LOGI(TAG, "1. Keo ga tay cam len MAX (2000) -> 2. Cam pin ESC -> nghe "
                "bip-bip -> 3. Keo ga ve MIN (1000)");

  rc_packet_t pkt = {0};
  uint16_t cur_us = MOTOR_US_MIN;
  uint32_t log_div = 0;

  while (1)
  {
    while (nrf24_available(&nrf))
    {
      nrf24_read(&nrf, (uint8_t *)&pkt, sizeof(rc_packet_t));
      cur_us = (uint16_t)throttle_to_us(pkt.chinhtocdoquat);
    }

    uint16_t out[MOTOR_COUNT] = {cur_us, cur_us, cur_us, cur_us};
    motor_pwm_write_all_us(out);

    if (++log_div >= 100) /* In log mỗi 500 ms */
    {
      log_div = 0;
      // ESP_LOGI(TAG, "ESC CALIB PWM = %u us (raw thr = %u)", cur_us,
      //          pkt.chinhtocdoquat);
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

/* ------------------------------------------------------------------ */
void app_main(void)
{
  i2c_master_bus_handle_t i2c;
  i2c_master_bus_config_t i2c_cfg = {
      .clk_source = I2C_CLK_SRC_DEFAULT,
      .i2c_port = I2C_NUM_0,
      .scl_io_num = PIN_I2C_SCL,
      .sda_io_num = PIN_I2C_SDA,
      .glitch_ignore_cnt = 7,
      .flags.enable_internal_pullup = true,
  };
  ESP_ERROR_CHECK(i2c_new_master_bus(&i2c_cfg, &i2c));
  ESP_LOGI(TAG, "I2C bus initialized on port %d (SCL=%d, SDA=%d)",
           i2c_cfg.i2c_port, i2c_cfg.scl_io_num, i2c_cfg.sda_io_num);
  qmc5883_config_t qmc_cfg = {
      .bus = i2c,
      .addr = QMC5883_ADDR_DEFAULT,
      .scl_speed_hz = 100000,
      .range = QMC5883_RANGE_8G,
      .odr = QMC5883_ODR_200HZ,
      .osr = QMC5883_OSR_512,
  };
  ESP_ERROR_CHECK(qmc5883_init(&qmc_cfg, &mag));

  spi_bus_config_t bus = {
      .mosi_io_num = PIN_SPI_MOSI,
      .miso_io_num = PIN_SPI_MISO,
      .sclk_io_num = PIN_SPI_SCLK,
      .quadwp_io_num = -1,
      .quadhd_io_num = -1,
      .max_transfer_sz = 64,
  };
  ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_DISABLED));

  /* Motor trước, giữ 1000us để ESC arm */
  const gpio_num_t mpins[MOTOR_COUNT] = {PIN_MOTOR1, PIN_MOTOR2, PIN_MOTOR3,
                                         PIN_MOTOR4};
  ESP_ERROR_CHECK(motor_pwm_init(mpins));

  if (PIN_STATUS_LED != GPIO_NUM_NC)
  {
    gpio_config_t led_cfg = {
        .pin_bit_mask =
            (1ULL << (uint32_t)(PIN_STATUS_LED >= 0 ? PIN_STATUS_LED : 0)),
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&led_cfg));
    gpio_set_level(PIN_STATUS_LED, 0);
  }

  ESP_ERROR_CHECK(icm20602_init(&imu, SPI2_HOST, PIN_IMU_CS));
  ESP_ERROR_CHECK(nrf24_init(&nrf, SPI2_HOST, PIN_NRF_CSN, PIN_NRF_CE));
  nrf24_open_reading_pipe(&nrf, 0, NRF_ADDR);
  nrf24_start_listening(&nrf);

  /* Khởi tạo PID bằng thư viện pid_controller.c */
  PID_Init(&rate_roll, 0.8f, 0.0f, 0.02f, 0.25f);
  PID_SetIntegralLimits(&rate_roll, -100.0f, 100.0f);
  PID_Init(&rate_pitch, 0.8f, 0.0f, 0.02f, 0.25f);
  PID_SetIntegralLimits(&rate_pitch, -100.0f, 100.0f);
  PID_Init(&rate_yaw, 1.0f, 1.0f, 0.0f, 0.25f);
  PID_SetIntegralLimits(&rate_yaw, -100.0f, 100.0f);

#if ESC_CALIB_ON_BOOT
  esc_calibrate_by_rc();
#endif

  /* Khởi tạo toàn bộ FreeRTOS objects trước khi dùng hoặc start tasks */
  xMutex_SPI = xSemaphoreCreateMutex();
  xMutex_I2C = xSemaphoreCreateMutex();
  xSem_NRF_IRQ = xSemaphoreCreateBinary();
  xEvent_Status = xEventGroupCreate();
  q_rc = xQueueCreate(1, sizeof(rc_stamped_t));
  q_mag = xQueueCreate(1, sizeof(qmc5883_data_t));
  q_telem = xQueueCreate(4, sizeof(telem_packet_t));
  xTimer_Failsafe = xTimerCreate("failsafe", pdMS_TO_TICKS(FAILSAFE_TIMEOUT_MS),
                                 pdFALSE, NULL, failsafe_timer_cb);
  xTimer_LED = xTimerCreate("led", pdMS_TO_TICKS(LED_TIMER_PERIOD_MS), pdTRUE,
                            NULL, led_timer_cb);
  configASSERT(xMutex_SPI && xMutex_I2C && xSem_NRF_IRQ && xEvent_Status &&
               q_rc && q_mag && q_telem && xTimer_Failsafe && xTimer_LED);
#if IMU_CALIB_ON_BOOT
  ESP_LOGI(TAG, "Giữ drone đứng yên nằm phẳng - calib gyro & accel...");
  ESP_ERROR_CHECK(icm20602_calibrate(&imu, 500));
#else
  imu.gyro_bias = (vec3f_t){0.208f, -1.660f, 1.348f};
  imu.accel_bias = (vec3f_t){0.029f, -0.036f, -0.034f};
#endif
  xEventGroupSetBits(xEvent_Status, BIT_IMU_OK);
  if (PIN_NRF_IRQ != GPIO_NUM_NC)
  {
    gpio_config_t irq_cfg = {
        .pin_bit_mask =
            (1ULL << (uint32_t)(PIN_NRF_IRQ >= 0 ? PIN_NRF_IRQ : 0)),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .intr_type = GPIO_INTR_NEGEDGE,
    };
    ESP_ERROR_CHECK(gpio_config(&irq_cfg));
    ESP_ERROR_CHECK(gpio_install_isr_service(0));
    ESP_ERROR_CHECK(gpio_isr_handler_add(PIN_NRF_IRQ, on_nrf_irq_isr, NULL));
  }

  xTimerStart(xTimer_LED, 0);
  // xTaskCreate(monitor_task, "mon", 3072, NULL, 1, NULL);
  xTaskCreate(mag_task, "mag", 3072, NULL, 2, NULL);
  xTaskCreate(nrf_task, "nrf", 3072, NULL, 4, NULL);
  xTaskCreate(control_task, "ctrl", 4096, NULL, 5, &h_ctrl);

  if (h_ctrl != NULL)
  {
    gptimer_handle_t timer;
    gptimer_config_t tcfg = {
        .clk_src = GPTIMER_CLK_SRC_DEFAULT,
        .direction = GPTIMER_COUNT_UP,
        .resolution_hz = 1000000,
    };
    ESP_ERROR_CHECK(gptimer_new_timer(&tcfg, &timer));
    gptimer_event_callbacks_t cbs = {.on_alarm = on_loop_alarm};
    ESP_ERROR_CHECK(gptimer_register_event_callbacks(timer, &cbs, NULL));
    ESP_ERROR_CHECK(gptimer_enable(timer));
    gptimer_alarm_config_t alarm = {
        .alarm_count = LOOP_PERIOD_US,
        .reload_count = 0,
        .flags.auto_reload_on_alarm = true,
    };
    ESP_ERROR_CHECK(gptimer_set_alarm_action(timer, &alarm));
    ESP_ERROR_CHECK(gptimer_start(timer));

    ESP_LOGI(TAG, "Flight loop @ %d Hz started", LOOP_HZ);
  }
  // int i = 1000;
  // vTaskDelay(pdMS_TO_TICKS(5000));
  // i = 1500;
  // while (1)
  // {
  //   uint16_t out[MOTOR_COUNT] = {i, i, i, i};
  //   motor_pwm_write_all_us(out);
  //   // ESP_LOGI(TAG, "MOTOR PWM = %u us", i);
  //   // i += 5;
  //   if (i > 2000)
  //     i = 1000;
  //   vTaskDelay(pdMS_TO_TICKS(20));
  // }
}
