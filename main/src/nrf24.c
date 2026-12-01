#include "nrf24.h"
#include <string.h>
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "nrf24";

/* Commands */
#define R_REGISTER    0x00
#define W_REGISTER    0x20
#define R_RX_PL_WID   0x60
#define R_RX_PAYLOAD  0x61
#define W_TX_PAYLOAD  0xA0
#define W_ACK_PAYLOAD 0xA8
#define FLUSH_TX      0xE1
#define FLUSH_RX      0xE2
#define ACTIVATE      0x50
#define NOP           0xFF

/* Registers */
#define REG_CONFIG      0x00
#define REG_EN_AA       0x01
#define REG_EN_RXADDR   0x02
#define REG_SETUP_AW    0x03
#define REG_SETUP_RETR  0x04
#define REG_RF_CH       0x05
#define REG_RF_SETUP    0x06
#define REG_STATUS      0x07
#define REG_RX_ADDR_P0  0x0A
#define REG_TX_ADDR     0x10
#define REG_RX_PW_P0    0x11
#define REG_FIFO_STATUS 0x17
#define REG_DYNPD       0x1C
#define REG_FEATURE     0x1D

/* Bits */
#define BIT_PRIM_RX   0
#define BIT_PWR_UP    1
#define BIT_RX_DR     6
#define BIT_TX_DS     5
#define BIT_MAX_RT    4
#define BIT_RX_EMPTY  0

#define RF_CHANNEL    76

/* 1 transaction = 1 lần CSN xuống. Trả về byte STATUS. */
static uint8_t xfer(nrf24_t *n, uint8_t cmd, const uint8_t *tx, uint8_t *rx, uint8_t len)
{
    uint8_t t_buf[33], r_buf[33];
    t_buf[0] = cmd;
    if (tx) memcpy(&t_buf[1], tx, len);
    else    memset(&t_buf[1], NOP, len);

    spi_transaction_t t = {
        .length = 8 * (len + 1),
        .tx_buffer = t_buf,
        .rx_buffer = r_buf,
    };
    if (spi_device_polling_transmit(n->spi, &t) != ESP_OK) return 0;

    if (rx) memcpy(rx, &r_buf[1], len);
    return r_buf[0];
}

static uint8_t read_reg(nrf24_t *n, uint8_t reg)
{
    uint8_t v = 0;
    xfer(n, R_REGISTER | reg, NULL, &v, 1);
    return v;
}

static void write_reg(nrf24_t *n, uint8_t reg, uint8_t val)
{
    xfer(n, W_REGISTER | reg, &val, NULL, 1);
}

static void write_buf(nrf24_t *n, uint8_t reg, const uint8_t *buf, uint8_t len)
{
    xfer(n, W_REGISTER | reg, buf, NULL, len);
}

uint8_t nrf24_get_status(nrf24_t *n) { return xfer(n, NOP, NULL, NULL, 0); }
void nrf24_flush_rx(nrf24_t *n)      { xfer(n, FLUSH_RX, NULL, NULL, 0); }
void nrf24_flush_tx(nrf24_t *n)      { xfer(n, FLUSH_TX, NULL, NULL, 0); }

esp_err_t nrf24_init(nrf24_t *n, spi_host_device_t host, gpio_num_t csn, gpio_num_t ce)
{
    n->ce = ce;
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << ce,
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&io);
    gpio_set_level(ce, 0);

    spi_device_interface_config_t dev = {
        .clock_speed_hz = 2 * 1000 * 1000,
        .mode = 0,
        .spics_io_num = csn,
        .queue_size = 2,
    };
    esp_err_t err = spi_bus_add_device(host, &dev, &n->spi);
    if (err != ESP_OK) return err;

    vTaskDelay(pdMS_TO_TICKS(100));          /* power-on reset */

    /* kiểm tra chip có mặt */
    write_reg(n, REG_SETUP_AW, 0x03);
    uint8_t aw = read_reg(n, REG_SETUP_AW);
    if (aw != 0x03) {
        ESP_LOGE(TAG, "nRF24 không phản hồi: SETUP_AW=0x%02X, STATUS=0x%02X (kiểm tra dây/nguồn 3.3V)",
                 aw, nrf24_get_status(n));
        return ESP_ERR_NOT_FOUND;
    }

    xfer(n, ACTIVATE, (const uint8_t[]){0x73}, NULL, 1);   /* chỉ cần cho nRF24L01 (không plus) */

    write_reg(n, REG_CONFIG, 0x0E);          /* EN_CRC, CRC 2B, PWR_UP, PRIM_TX */
    vTaskDelay(pdMS_TO_TICKS(5));            /* Tstby */
    write_reg(n, REG_EN_AA, 0x01);
    write_reg(n, REG_EN_RXADDR, 0x01);
    write_reg(n, REG_SETUP_RETR, 0x2F);      /* ARD 750us, ARC 15 */
    write_reg(n, REG_RF_CH, RF_CHANNEL);
    write_reg(n, REG_RF_SETUP, 0x26);        /* 250kbps, 0dBm */
    write_reg(n, REG_FEATURE, 0x06);         /* EN_DPL + EN_ACK_PAY */
    write_reg(n, REG_DYNPD, 0x01);
    write_reg(n, REG_STATUS, 0x70);
    nrf24_flush_rx(n);
    nrf24_flush_tx(n);

    ESP_LOGI(TAG, "nRF24 OK, ch=%d", RF_CHANNEL);
    return ESP_OK;
}

/* ============================ RX ============================ */

void nrf24_open_reading_pipe(nrf24_t *n, uint8_t pipe, const uint8_t addr[5])
{
    if (pipe > 5) return;

    if (pipe <= 1) write_buf(n, REG_RX_ADDR_P0 + pipe, addr, 5);
    else           write_reg(n, REG_RX_ADDR_P0 + pipe, addr[0]);

    if (pipe == 0) write_reg(n, REG_RX_PW_P0, 32);

    write_reg(n, REG_EN_RXADDR, read_reg(n, REG_EN_RXADDR) | (1 << pipe));
}

void nrf24_set_payload_size(nrf24_t *n, uint8_t pipe, uint8_t size)
{
    if (pipe > 5) return;
    if (size < 1) size = 1;
    if (size > 32) size = 32;
    write_reg(n, REG_FEATURE, 0x00);
    write_reg(n, REG_DYNPD, 0x00);
    write_reg(n, REG_RX_PW_P0 + pipe, size);
}

void nrf24_start_listening(nrf24_t *n)
{
    /* Che MASK_TX_DS (bit 5) và MASK_MAX_RT (bit 4) khi ở RX mode để IRQ chỉ báo RX_DR */
    uint8_t cfg = read_reg(n, REG_CONFIG) | (1 << BIT_PRIM_RX) | (1 << BIT_PWR_UP) | (1 << 5) | (1 << 4);
    write_reg(n, REG_CONFIG, cfg);
    write_reg(n, REG_STATUS, 0x70);
    gpio_set_level(n->ce, 1);
    esp_rom_delay_us(150);                   /* Tstby2a = 130us */
}

void nrf24_stop_listening(nrf24_t *n)
{
    gpio_set_level(n->ce, 0);
    uint8_t cfg = read_reg(n, REG_CONFIG) & ~((1 << BIT_PRIM_RX) | (1 << 5) | (1 << 4));
    write_reg(n, REG_CONFIG, cfg);
    esp_rom_delay_us(200);
}

bool nrf24_available(nrf24_t *n)
{
    /* Dùng FIFO_STATUS thay vì cờ RX_DR: không bỏ sót gói khi FIFO còn nhiều gói */
    return !(read_reg(n, REG_FIFO_STATUS) & (1 << BIT_RX_EMPTY));
}

uint8_t nrf24_get_payload_size(nrf24_t *n)
{
    uint8_t w = 0;
    xfer(n, R_RX_PL_WID, NULL, &w, 1);
    if (w > 32) {
        nrf24_flush_rx(n);
        return 0;
    }
    return w;
}

void nrf24_read(nrf24_t *n, uint8_t *buf, uint8_t len)
{
    if (len > 32) len = 32;
    xfer(n, R_RX_PAYLOAD, NULL, buf, len);
    write_reg(n, REG_STATUS, (1 << BIT_RX_DR) | (1 << BIT_TX_DS) | (1 << BIT_MAX_RT));
}

void nrf24_write_ack_payload(nrf24_t *n, uint8_t pipe, const uint8_t *buf, uint8_t len)
{
    if (len > 32) len = 32;
    xfer(n, W_ACK_PAYLOAD | (pipe & 0x07), buf, NULL, len);
}

/* ============================ TX ============================ */

void nrf24_open_writing_pipe(nrf24_t *n, const uint8_t addr[5])
{
    write_buf(n, REG_TX_ADDR, addr, 5);
    write_buf(n, REG_RX_ADDR_P0, addr, 5);   /* để nhận Auto-ACK */
}

bool nrf24_write(nrf24_t *n, const uint8_t *buf, uint8_t len)
{
    if (len > 32) len = 32;

    gpio_set_level(n->ce, 0);
    write_reg(n, REG_CONFIG, read_reg(n, REG_CONFIG) & ~(1 << BIT_PRIM_RX));

    xfer(n, W_TX_PAYLOAD, buf, NULL, len);

    gpio_set_level(n->ce, 1);
    esp_rom_delay_us(15);                    /* xung CE >= 10us */
    gpio_set_level(n->ce, 0);

    /* ARC=15, ARD=750us ở 250kbps có thể mất ~30ms nếu mất gói hoàn toàn */
    int64_t t0 = esp_timer_get_time();
    uint8_t status;
    do {
        status = nrf24_get_status(n);
        if (status & ((1 << BIT_TX_DS) | (1 << BIT_MAX_RT))) break;
    } while (esp_timer_get_time() - t0 < 40000);

    write_reg(n, REG_STATUS, (1 << BIT_TX_DS) | (1 << BIT_MAX_RT));

    if (status & (1 << BIT_MAX_RT)) {
        nrf24_flush_tx(n);
        return false;
    }
    return (status & (1 << BIT_TX_DS)) != 0;
}
