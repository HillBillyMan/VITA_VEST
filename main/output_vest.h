/*
 * output_vest.h  –  RGB LEDs, buzzer, cooler relay, button, and alert logic
 *
 * RGB LEDs (active-LOW)
 * ─────────────────────
 *   RED   → GPIO  8
 *   GREEN → GPIO  9
 *   BLUE  → GPIO  7
 *
 * Buzzer (LEDC PWM, 4 kHz)
 * ────────────────────────
 *   GPIO 10  – LEDC_CHANNEL_0, LEDC_TIMER_0, low-speed mode, 10-bit resolution
 *
 * Cooler relay (5 GPIOs driven in parallel, active-HIGH)
 * ──────────────────────────────────────────────────────
 *   GPIO 47, 14, 36, 1, 11
 *   Boot self-test: 500 ms pulse on all pins at startup.
 *
 * Manual toggle button (active-LOW)
 * ──────────────────────────────────
 *   GPIO 39 (input-only pin, internal pull-up enabled)
 *   Short press toggles the manual cooler override.
 *
 * Alert thresholds (vest_control_task)
 * ─────────────────────────────────────
 *   temp > 35 °C  → CRITICAL  (red LED, buzzer ON,  GPS ON,  cooler ON)
 *   temp ≥ 30 °C  → WARNING   (blue LED, buzzer OFF, GPS ON,  cooler ON)
 *   temp < 30 °C  → NORMAL    (green LED,buzzer OFF, GPS OFF, cooler per manual)
 *
 * Initialisation order (performed by app_main)
 * ────────────────────────────────────────────
 *   1. vest_outputs_init()
 *   2. xTaskCreate(vest_buzzer_task, ...)
 *   3. xTaskCreate(vest_button_task, ...)
 *   4. xTaskCreate(vest_control_task, ...)
 */
#ifndef OUTPUT_VEST_H
#define OUTPUT_VEST_H

#include <stdbool.h>

/* ── Init ─────────────────────────────────────────────────────────── */

/**
 * @brief  Configure all output and input GPIOs:
 *           - RGB LEDs (GPIO 7, 8, 9) as outputs, off at boot.
 *           - LED self-test: R → G → B → off  (200 ms each).
 *           - Cooler relay pins (GPIO 47, 14, 36, 1, 11) as outputs.
 *           - Cooler boot pulse: 500 ms so wiring can be verified.
 *           - Button (GPIO 39) as input with internal pull-up.
 *         Call once from app_main before starting any tasks.
 */
void vest_outputs_init(void);

/* ── FreeRTOS tasks ───────────────────────────────────────────────── */

/**
 * @brief  Initialises the LEDC buzzer (GPIO 10, 4 kHz) then loops,
 *         toggling the buzzer duty based on the internal buzzer_on flag.
 *         Pattern: 400 ms on / 800 ms off when active.
 *         pvParameter is unused; pass NULL.
 */
void vest_buzzer_task(void *arg);

/**
 * @brief  Polls GPIO 39 at 10 Hz with 30 ms debounce.
 *         Each falling edge toggles the manual cooler override.
 *         pvParameter is unused; pass NULL.
 */
void vest_button_task(void *arg);

/**
 * @brief  Main 1 Hz alert and output control task.
 *
 *         Each cycle:
 *           1. Reads temp from vest_mlx90614_read_temp_c()
 *              and BPM from vest_get_bpm().
 *           2. Applies alert thresholds → sets RGB LED and buzzer flag.
 *           3. Controls cooler (auto + manual override).
 *           4. Updates GPS string via gps_update().
 *           5. Logs state to serial.
 *
 *         pvParameter is unused; pass NULL.
 */
void vest_control_task(void *arg);

/* ── Getters (called from espnow_vest.c send task) ───────────────── */

/** @return  true while any cooler relay pin is asserted.              */
bool cooler_is_on(void);

/** @return  true when GPS should be active (temp ≥ 30 °C).            */
bool vest_gps_active(void);

#endif /* OUTPUT_VEST_H */
