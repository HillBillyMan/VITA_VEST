/*
 * main_vest.c  –  Vita-Vest  (app_main)
 *
 * Top-level boot sequence.  All subsystem logic lives in dedicated modules:
 *
 *   i2c_sensor_vest.c / .h  –  I2C bus, MAX30102 (HR), MLX90614 (temp)
 *   gps_vest.c        / .h  –  GPS UART (mock simulation)
 *   output_vest.c     / .h  –  RGB LEDs, buzzer, cooler relay, button,
 *                               1 Hz control/alert task
 *   espnow_vest.c     / .h  –  ESP-NOW send-only layer → gateway JSON
 *
 * Initialisation order
 * ────────────────────
 *   1.  NVS flash              (required before WiFi / ESP-NOW)
 *   2.  vest_espnow_wifi_init() WiFi STA up, channel set
 *   3.  vest_espnow_init()      ESP-NOW core + gateway peer registered
 *   4.  vest_i2c_init()         I2C bus + MAX30102 + MLX90614 handles
 *   5.  vest_max30102_init()    MAX30102 configuration registers
 *   6.  gps_init()              UART2 for GPS
 *   7.  vest_outputs_init()     RGB LEDs, cooler relay, button GPIO
 *   8.  Task creation
 *
 * Task summary
 * ────────────
 *   vest_hr_task          (pri 6, core 1) – MAX30102 peak detection  100 Hz
 *   vest_buzzer_task      (pri 4, core 0) – LEDC buzzer pattern
 *   vest_button_task      (pri 5, core 0) – GPIO 39 manual toggle    10 Hz
 *   vest_control_task     (pri 4, core 0) – alert logic + outputs     1 Hz
 *   vest_espnow_send_task (pri 4, core 0) – JSON → gateway ESP-NOW   1 Hz
 */

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "nvs_flash.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_mac.h"

#include "i2c_sensor_vest.h"
#include "gps_vest.h"
#include "output_vest.h"
#include "espnow_vest.h"

static const char *TAG = "main_vest";

void app_main(void)
{
    esp_log_level_set("*", ESP_LOG_INFO);
    ESP_LOGI(TAG, "=== Vita-Vest booting ===");

    /* ── 1. NVS ──────────────────────────────────────────────────────── */
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES ||
        ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    /* ── 2. WiFi (must precede ESP-NOW) ──────────────────────────────── */
    vest_espnow_wifi_init();

    /* ── 3. ESP-NOW – registers gateway peer, sets ready flag ─────────── */
    ESP_ERROR_CHECK(vest_espnow_init());

    /* ── 4. I2C bus + device handles ─────────────────────────────────── */
    vest_i2c_init();

    /* ── 5. MAX30102 configuration registers ─────────────────────────── */
    vest_max30102_init();

    /* ── 6. GPS UART ─────────────────────────────────────────────────── */
    gps_init();

    /* ── 7. Outputs: RGB LEDs, cooler relay, button ──────────────────── */
    vest_outputs_init();

    /* ── 8. Tasks ────────────────────────────────────────────────────── */

    /* HR peak detection – I2C heavy, pinned to core 1               */
    xTaskCreatePinnedToCore(vest_hr_task,          "hr",
                             4096, NULL, 6, NULL, 1);

    /* Buzzer LEDC pattern driver                                     */
    xTaskCreatePinnedToCore(vest_buzzer_task,       "buzzer",
                             2048, NULL, 4, NULL, 0);

    /* Manual cooler button (GPIO 39)                                 */
    xTaskCreatePinnedToCore(vest_button_task,       "button",
                             2048, NULL, 5, NULL, 0);

    /* 1 Hz alert + output control (reads sensors, drives LED/relay)  */
    xTaskCreatePinnedToCore(vest_control_task,      "control",
                             4096, NULL, 4, NULL, 0);

    /* 1 Hz ESP-NOW JSON transmit to gateway                          */
    xTaskCreatePinnedToCore(vest_espnow_send_task,  "espnow_tx",
                             4096, NULL, 4, NULL, 0);

    ESP_LOGI(TAG, "All tasks started | Gateway: " MACSTR,
             MAC2STR(g_vest_gateway_mac));
}