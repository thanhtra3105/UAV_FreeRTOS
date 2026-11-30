#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"

typedef struct {
    spi_device_handle_t spi;
    gpio_num_t ce;
} nrf24_t;

esp_err_t nrf24_init(nrf24_t *n, spi_host_device_t host, gpio_num_t csn, gpio_num_t ce);

/* ---- RX (phía drone) ---- */
void    nrf24_open_reading_pipe(nrf24_t *n, uint8_t pipe, const uint8_t addr[5]);
void    nrf24_set_payload_size(nrf24_t *n, uint8_t pipe, uint8_t size); /* Static payload (khớp disableDynamicPayloads) */
void    nrf24_start_listening(nrf24_t *n);
void    nrf24_stop_listening(nrf24_t *n);
bool    nrf24_available(nrf24_t *n);                 /* RX FIFO có gói? */
uint8_t nrf24_get_payload_size(nrf24_t *n);          /* dynamic payload, 0 nếu lỗi (đã flush) */
void    nrf24_read(nrf24_t *n, uint8_t *buf, uint8_t len);
void    nrf24_write_ack_payload(nrf24_t *n, uint8_t pipe, const uint8_t *buf, uint8_t len);

/* ---- TX (phía tay cầm, giữ lại cho đủ bộ) ---- */
void nrf24_open_writing_pipe(nrf24_t *n, const uint8_t addr[5]);
bool nrf24_write(nrf24_t *n, const uint8_t *buf, uint8_t len);   /* true = có ACK */

uint8_t nrf24_get_status(nrf24_t *n);
void    nrf24_flush_rx(nrf24_t *n);
void    nrf24_flush_tx(nrf24_t *n);
