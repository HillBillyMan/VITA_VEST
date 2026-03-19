/*
 * i2c_sensor_vest.h  –  MAX30102 (heart rate) + MLX90614 (body temperature)
 *
 * All I2C sensor state is kept as module-level statics.  Other translation
 * units access measurements exclusively through the getter functions below.
 *
 * Hardware mapping
 * ────────────────
 *   I2C SDA  → GPIO 21
 *   I2C SCL  → GPIO 12
 *   MAX30102  → 0x57  (IR FIFO, 18-bit)
 *   MLX90614  → 0x5A  (TOBJ1 object temperature)
 *
 * Initialisation order
 * ────────────────────
 *   1. vest_i2c_init()        – creates bus + registers both device handles
 *   2. vest_max30102_init()   – writes configuration registers
 *   3. xTaskCreate(vest_hr_task, ...) – starts HR peak-detection loop
 *
 * After that, any task may call:
 *   vest_get_bpm()             – latest calculated BPM (0 = no finger)
 *   vest_mlx90614_read_temp_c()– live temperature reading in °C
 */
#ifndef I2C_SENSOR_VEST_H
#define I2C_SENSOR_VEST_H

#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* ── Bus init ─────────────────────────────────────────────────────── */

/**
 * @brief  Create the I2C master bus (I2C_NUM_0, SDA=21, SCL=12) and
 *         register device handles for MAX30102 and MLX90614.
 *         Must be called once from app_main before any sensor function.
 */
void vest_i2c_init(void);

/* ── MAX30102 ─────────────────────────────────────────────────────── */

/**
 * @brief  Write MAX30102 configuration registers (reset → SpO2 mode,
 *         18-bit ADC, ~25 mA LED current) and wait 10 ms to stabilise.
 *         Call after vest_i2c_init() and before starting vest_hr_task.
 */
void vest_max30102_init(void);

/**
 * @brief  FreeRTOS task: reads IR FIFO at ~100 Hz, applies a DC-removal
 *         filter and peak-detector to estimate BPM.
 *         Detects finger on/off via DC IR threshold (50 000 / 45 000).
 *         Result is stored internally; read with vest_get_bpm().
 *         pvParameter is unused; pass NULL.
 */
void vest_hr_task(void *arg);

/** @return  Latest BPM estimate, or 0 when no finger is detected.     */
int vest_get_bpm(void);

/* ── MLX90614 ─────────────────────────────────────────────────────── */

/**
 * @brief  Read TOBJ1 from the MLX90614 and return the object temperature
 *         in degrees Celsius.  Safe to call from any task context.
 * @return  Temperature in °C, or 0.0 on I2C error.
 */
float vest_mlx90614_read_temp_c(void);

#endif /* I2C_SENSOR_VEST_H */
