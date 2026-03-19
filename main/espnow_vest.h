/*
 * espnow_vest.h  –  ESP-NOW send-only layer for the Vita-Vest
 *
 * Architecture
 * ────────────
 * The vest is a TRANSMIT-ONLY ESP-NOW node.  It sends a JSON sensor
 * payload to a single hardcoded gateway peer and never participates in
 * the walkie-talkie discovery/broadcast handshake used by the helmet.
 *
 * The gateway (espnow_handler_gateway.c) runs is_json_payload() on every
 * received frame and silently drops anything that does not start with '{'
 * and end with '}'.  All frames sent here are formatted as JSON to pass
 * that filter and reach the MQTT broker.
 *
 * Gateway configuration
 * ─────────────────────
 * Flash the gateway firmware first and read the boot log:
 *
 *   ╔══════════════════════════════════════════════════╗
 *   ║          GATEWAY DIAGNOSTIC INFORMATION          ║
 *   ║  Gateway MAC : AA:BB:CC:DD:EE:FF              ║
 *   ║  AP channel  : 6                               ║
 *   ╚══════════════════════════════════════════════════╝
 *
 * Then update ESPNOW_VEST_CHANNEL and g_vest_gateway_mac in espnow_vest.c
 * to match those values before flashing the vest.
 *
 * JSON payload (published to espnow/gateway/<VEST_MAC>)
 * ──────────────────────────────────────────────────────
 *   {"id":"USER_DEVICE_001","temp":36.50,"bpm":72,
 *    "gps":"GPS ON: Lat=45.4221, Lon=-75.6994","cooler":true}
 *
 * Initialisation order (performed by app_main)
 * ────────────────────────────────────────────
 *   1. vest_espnow_wifi_init()  – WiFi STA up, channel set
 *   2. vest_espnow_init()       – esp_now_init + gateway peer registered
 *   3. xTaskCreate(vest_espnow_send_task, ...)
 */
#ifndef ESPNOW_VEST_H
#define ESPNOW_VEST_H

#include "esp_err.h"

/**
 * Gateway MAC address (defined in espnow_vest.c).
 * Exposed here so app_main() can print it in the boot summary log.
 * To change the target gateway, update the initialiser in espnow_vest.c.
 */
extern uint8_t g_vest_gateway_mac[6];

/**
 * @brief  Bring up WiFi in station mode on ESPNOW_VEST_CHANNEL.
 *         No AP association is attempted; the radio is used by ESP-NOW only.
 *         Must be called before vest_espnow_init().
 */
void vest_espnow_wifi_init(void);

/**
 * @brief  Initialise the ESP-NOW stack, register send/receive callbacks,
 *         and add the gateway as the sole unicast peer (channel = 0, which
 *         always tracks the current WiFi operating channel).
 *         Must be called after vest_espnow_wifi_init().
 * @return ESP_OK on success.
 */
esp_err_t vest_espnow_init(void);

/**
 * @brief  FreeRTOS task: builds a JSON sensor payload every second and
 *         transmits it to the gateway via ESP-NOW.
 *
 *         Reads from all sensor and output modules via their public
 *         getter APIs:
 *           vest_mlx90614_read_temp_c(), vest_get_bpm(),
 *           gps_get_reading(), cooler_is_on(), vest_gps_active()
 *
 *         The payload is held to ≤ 249 bytes (ESP-NOW maximum is 250 bytes
 *         inclusive of the null terminator sent as part of the JSON string).
 *
 *         pvParameter is unused; pass NULL.
 */
void vest_espnow_send_task(void *arg);

#endif /* ESPNOW_VEST_H */
