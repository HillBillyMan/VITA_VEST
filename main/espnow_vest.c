/*
 * espnow_vest.c  –  ESP-NOW send-only layer for the Vita-Vest
 *
 * KEY DIFFERENCES FROM espnow_handle.c (helmet):
 *   • No walkie-talkie subsystem.  No broadcast discovery, no audio,
 *     no PTT button polling.  The vest has a single purpose: send sensor
 *     JSON to the gateway at 1 Hz.
 *   • Single peer: the hardcoded gateway MAC.  peer.channel = 0 means
 *     "always use the current WiFi channel", which stays aligned with the
 *     gateway AP channel without any static configuration after initial setup.
 *   • The receive callback is registered but only logs frames (the gateway
 *     may send ACKs or command packets in a future revision).
 *   • espnow_ready flag: vest_espnow_send_task() spins until
 *     vest_espnow_init() completes, matching the helmet's pattern.
 *
 * CHANNEL ALIGNMENT:
 *   The gateway radio is locked to its AP's WiFi channel.  This vest must
 *   transmit on the same channel.  Set ESPNOW_VEST_CHANNEL to the value
 *   printed by the gateway at boot ("AP channel: N") and update
 *   g_vest_gateway_mac to match the gateway's MAC address.
 */

#include "espnow_vest.h"
#include "i2c_sensor_vest.h"
#include "gps_vest.h"
#include "output_vest.h"

#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_wifi.h"
#include "esp_now.h"
#include "esp_mac.h"
#include "esp_log.h"
#include "esp_err.h"

static const char *TAG = "espnow_vest";

/* ══════════════════════════════════════════════════════════════════
 * Configuration – UPDATE THESE TWO VALUES AFTER READING THE GATEWAY LOG
 * ══════════════════════════════════════════════════════════════════
 *
 * HOW TO:
 *   1. Flash and boot the gateway.  Open its serial monitor.
 *   2. Read the "GATEWAY DIAGNOSTIC INFORMATION" block.
 *   3. Copy "Gateway MAC" byte-by-byte into g_vest_gateway_mac[].
 *   4. Set ESPNOW_VEST_CHANNEL to the "AP channel" value.
 *   5. Re-flash the vest.
 */

#define ESPNOW_VEST_CHANNEL  1          /* <- SET TO GATEWAY AP CHANNEL */

/* Gateway MAC address (sensor JSON destination)                        */
uint8_t g_vest_gateway_mac[ESP_NOW_ETH_ALEN] =
    { 0x94, 0xa9, 0x90, 0x0c, 0xf0, 0xe0 };  /* <- SET TO GATEWAY MAC */

/* ── Device identifier included in every JSON payload ──────────────── */
#define DEVICE_ID  "USER_DEVICE_001"

/* ── Internal ready flag ────────────────────────────────────────────── */
static volatile bool s_espnow_ready = false;

/* ══════════════════════════════════════════════════════════════════
 * ESP-NOW callbacks
 * ══════════════════════════════════════════════════════════════════ */

/*
 * vest_send_cb
 * ────────────
 * Called after every esp_now_send() attempt.  Logs TX result at debug
 * level (success) or warning level (failure) to keep the serial output
 * clean during normal 1 Hz operation.
 *
 * NOTE: Only frames addressed to g_vest_gateway_mac should appear here.
 *       There are no other peers registered, so any other destination
 *       would indicate a misconfiguration.
 */
static void vest_send_cb(const esp_now_send_info_t *tx_info,
                          esp_now_send_status_t      status)
{
    if (!tx_info) return;
    if (status == ESP_NOW_SEND_SUCCESS) {
        ESP_LOGD(TAG, "TX OK  → " MACSTR, MAC2STR(tx_info->des_addr));
    } else {
        ESP_LOGW(TAG, "TX FAIL → " MACSTR
                      "  (check channel & gateway MAC)",
                 MAC2STR(tx_info->des_addr));
    }
}

/*
 * vest_recv_cb
 * ────────────
 * Logs incoming frames for diagnostics (gateway ACKs, future commands).
 * The vest does not parse or act on received frames in the current revision.
 */
static void vest_recv_cb(const esp_now_recv_info_t *recv_info,
                          const uint8_t *data, int len)
{
    if (!recv_info || !data || len <= 0) return;
    ESP_LOGI(TAG, "RX from " MACSTR " – %d bytes",
             MAC2STR(recv_info->src_addr), len);
}

/* ══════════════════════════════════════════════════════════════════
 * vest_espnow_wifi_init()
 * ══════════════════════════════════════════════════════════════════ */

void vest_espnow_wifi_init(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_channel(ESPNOW_VEST_CHANNEL,
                                          WIFI_SECOND_CHAN_NONE));

    uint8_t self_mac[ESP_NOW_ETH_ALEN];
    esp_wifi_get_mac(ESP_IF_WIFI_STA, self_mac);
    ESP_LOGI(TAG,
             "WiFi STA ready | channel=%d | self MAC: " MACSTR,
             ESPNOW_VEST_CHANNEL, MAC2STR(self_mac));
}

/* ══════════════════════════════════════════════════════════════════
 * vest_espnow_init()
 * ══════════════════════════════════════════════════════════════════ */

esp_err_t vest_espnow_init(void)
{
    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_send_cb(vest_send_cb));
    ESP_ERROR_CHECK(esp_now_register_recv_cb(vest_recv_cb));

    /*
     * Register the gateway as the single unicast peer.
     *
     * peer.channel = 0  →  "use the current WiFi channel".
     * This matches exactly how the gateway registers its broadcast peer
     * (espnow_handler_gateway.c line "peer->channel = 0") and avoids a
     * static channel mismatch if the AP ever changes channel.
     *
     * peer.encrypt = false  →  no LMK encryption on this link.
     * The gateway's broadcast peer is also unencrypted, so frames are
     * accepted without a matching LMK.
     */
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, g_vest_gateway_mac, ESP_NOW_ETH_ALEN);
    peer.channel = 0;                /* 0 = track current WiFi channel  */
    peer.ifidx   = ESP_IF_WIFI_STA;
    peer.encrypt = false;

    esp_err_t ret = esp_now_add_peer(&peer);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to add gateway peer: %s", esp_err_to_name(ret));
        esp_now_deinit();
        return ret;
    }

    s_espnow_ready = true;
    ESP_LOGI(TAG, "ESP-NOW ready | gateway peer: " MACSTR,
             MAC2STR(g_vest_gateway_mac));
    return ESP_OK;
}

/* ══════════════════════════════════════════════════════════════════
 * vest_espnow_send_task()  –  1 Hz JSON transmit loop
 * ══════════════════════════════════════════════════════════════════ */

void vest_espnow_send_task(void *arg)
{
    char gps_buf[64];
    char payload[250];    /* hard limit: ESP-NOW max payload is 250 bytes */

    ESP_LOGI(TAG, "Send task started (1 Hz → gateway " MACSTR ")",
             MAC2STR(g_vest_gateway_mac));

    while (1) {
        /* Wait until vest_espnow_init() has completed                 */
        if (!s_espnow_ready) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        /* ── Gather sensor readings ── */
        float temp_c  = vest_mlx90614_read_temp_c();
        int   bpm     = vest_get_bpm();
        bool  cool_on = cooler_is_on();
        bool  gps_on  = vest_gps_active();

        gps_get_reading(gps_buf, sizeof(gps_buf));

        /* ── Build JSON payload ──
         *
         * Format is validated by the gateway's is_json_payload() which
         * requires: first byte = '{', last byte = '}', all bytes printable.
         * Do NOT use binary encoding or non-ASCII characters.
         *
         * Published MQTT topic: espnow/gateway/<VEST_STA_MAC>
         */
        int n = snprintf(payload, sizeof(payload),
                         "{\"id\":\"%s\","
                         "\"temp\":%.2f,"
                         "\"bpm\":%d,"
                         "\"gps\":\"%s\","
                         "\"cooler\":%s}",
                         DEVICE_ID,
                         temp_c,
                         bpm,
                         gps_buf,
                         cool_on ? "true" : "false");

        /* Guard: truncation would break the closing '}' and fail the
         * gateway's is_json_payload() check.  Log a warning if close. */
        if (n >= (int)sizeof(payload) - 1) {
            ESP_LOGW(TAG, "Payload truncated! (%d bytes wanted)", n);
        }

        size_t len = (size_t)n < sizeof(payload) ? (size_t)n
                                                  : sizeof(payload) - 1;

        /* ── Serial log ── */
        ESP_LOGI(TAG, "TX %u bytes: %s", (unsigned)len, payload);

        /* ── Transmit to gateway only ── */
        esp_err_t err = esp_now_send(g_vest_gateway_mac,
                                      (const uint8_t *)payload, len);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "esp_now_send error: %s", esp_err_to_name(err));
        }

        vTaskDelay(pdMS_TO_TICKS(1000));   /* 1 Hz */
    }
}
