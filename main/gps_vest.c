/*
 * gps_vest.c  –  GPS UART reader (UART2, mock simulation)
 *
 * In the current hardware revision the GPS module is not yet wired to an
 * actual serial stream, so gps_update() generates a simulated coordinate
 * near Ottawa whenever GPS is requested as active.  Swap the body of
 * gps_update() for real UART parsing when the module is connected.
 */

#include "gps_vest.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_log.h"

static const char *TAG = "gps_vest";

/* ── UART config ──────────────────────────────────────────────────── */
#define GPS_UART_NUM      UART_NUM_2
#define GPS_UART_TX_PIN   17
#define GPS_UART_RX_PIN   16
#define GPS_UART_BAUD     9600
#define GPS_UART_BUF_SIZE 1024

/* ── Simulated base coordinates (Ottawa) ─────────────────────────── */
#define GPS_BASE_LAT   45.4215f
#define GPS_BASE_LON  -75.6990f

/* ── Internal state ───────────────────────────────────────────────── */
#define GPS_READING_MAX 64
static char s_last_reading[GPS_READING_MAX] = "GPS OFF";

/* ══════════════════════════════════════════════════════════════════
 * Public API
 * ══════════════════════════════════════════════════════════════════ */

void gps_init(void)
{
    uart_config_t cfg = {
        .baud_rate  = GPS_UART_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
    };
    ESP_ERROR_CHECK(uart_driver_install(GPS_UART_NUM,
                                         GPS_UART_BUF_SIZE * 2,
                                         0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(GPS_UART_NUM, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(GPS_UART_NUM,
                                  GPS_UART_TX_PIN, GPS_UART_RX_PIN,
                                  UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_LOGI(TAG, "GPS UART2 ready (TX=%d RX=%d baud=%d)",
             GPS_UART_TX_PIN, GPS_UART_RX_PIN, GPS_UART_BAUD);
}

void gps_update(bool active)
{
    if (active) {
        /* Simulated position: add small random offset to base coords  */
        float lat = GPS_BASE_LAT + ((rand() % 100) / 10000.0f);
        float lon = GPS_BASE_LON - ((rand() % 100) / 10000.0f);
        snprintf(s_last_reading, sizeof(s_last_reading),
                 "GPS ON: Lat=%.4f, Lon=%.4f", lat, lon);
    } else {
        snprintf(s_last_reading, sizeof(s_last_reading), "GPS OFF");
    }
    ESP_LOGD(TAG, "%s", s_last_reading);
}

void gps_get_reading(char *buf, size_t len)
{
    if (!buf || len == 0) return;
    strncpy(buf, s_last_reading, len - 1);
    buf[len - 1] = '\0';
}
