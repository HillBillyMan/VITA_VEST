/*
 * gps_vest.h  –  GPS UART reader (UART2, mock simulation)
 *
 * When GPS is active, gps_update() generates a simulated NMEA-style
 * coordinate string near Ottawa (45.4215 N, -75.699 W) to represent
 * real GPS hardware in the field.  When inactive it stores "GPS OFF".
 *
 * Hardware mapping
 * ────────────────
 *   UART2  TX → GPIO 17
 *   UART2  RX → GPIO 16
 *   Baud       9600
 *
 * Usage
 * ─────
 *   1. Call gps_init() once from app_main.
 *   2. Call gps_update(active) from the control or transmit task each cycle.
 *   3. Call gps_get_reading(buf, len) to read the latest string.
 */
#ifndef GPS_VEST_H
#define GPS_VEST_H

#include <stddef.h>
#include <stdbool.h>

/**
 * @brief  Install the UART2 driver (TX=17, RX=16, 9600 baud).
 *         Call once from app_main before starting any task.
 */
void gps_init(void);

/**
 * @brief  Refresh the internal GPS reading.
 *         When active=true, generates a simulated lat/lon string.
 *         When active=false, stores the string "GPS OFF".
 *         Safe to call from any single task context.
 * @param  active  true to produce a coordinate string, false for "GPS OFF".
 */
void gps_update(bool active);

/**
 * @brief  Copy the last reading produced by gps_update() into buf.
 * @param  buf  Destination buffer.
 * @param  len  Size of buf in bytes.
 */
void gps_get_reading(char *buf, size_t len);

#endif /* GPS_VEST_H */
