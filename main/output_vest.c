/*
 * output_vest.c  –  RGB LEDs, buzzer, cooler relay, button, and alert logic
 *
 * vest_control_task() is the primary 1 Hz monitoring loop.  It reads sensor
 * values through the public getter APIs (i2c_sensor_vest.h, gps_vest.h),
 * applies alert thresholds, and drives all physical outputs.  The separate
 * vest_espnow_send_task() (in espnow_vest.c) independently reads the same
 * getters to build the gateway JSON payload.
 */

#include "output_vest.h"
#include "i2c_sensor_vest.h"
#include "gps_vest.h"

#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_log.h"

static const char *TAG = "output_vest";

/* ── RGB LED pins (active-LOW) ────────────────────────────────────── */
#define RGB_RED_PIN    GPIO_NUM_8
#define RGB_GREEN_PIN  GPIO_NUM_9
#define RGB_BLUE_PIN   GPIO_NUM_7

/* ── Buzzer (LEDC) ────────────────────────────────────────────────── */
#define BUZZER_GPIO      GPIO_NUM_10
#define LEDC_TIMER_N     LEDC_TIMER_0
#define LEDC_MODE_N      LEDC_LOW_SPEED_MODE
#define LEDC_CHANNEL_N   LEDC_CHANNEL_0
#define LEDC_DUTY_RES_N  LEDC_TIMER_10_BIT
#define LEDC_FREQUENCY_N 4000          /* Hz */
#define LEDC_DUTY_ON     512           /* 50 % of 10-bit range */

/* ── Cooler relay pins (active-HIGH, all driven together) ─────────── */
#define COOLER_PIN1   GPIO_NUM_47
#define COOLER_PIN2   GPIO_NUM_14
#define COOLER_PIN3   GPIO_NUM_36
#define COOLER_PIN4   GPIO_NUM_1
#define COOLER_PIN5   GPIO_NUM_11

/* ── Manual toggle button (active-LOW) ───────────────────────────── */
#define BUTTON_PIN    GPIO_NUM_39

/* ── Alert thresholds ─────────────────────────────────────────────── */
#define TEMP_CRITICAL  35.0f   /* °C */
#define TEMP_WARNING   30.0f   /* °C */

/* ── Module state ─────────────────────────────────────────────────── */
static volatile bool s_buzzer_on           = false;
static volatile bool s_cooler_on           = false;
static volatile bool s_manual_toggle       = false;
static volatile bool s_gps_active_flag     = false;

/* ══════════════════════════════════════════════════════════════════
 * Private output helpers
 * ══════════════════════════════════════════════════════════════════ */

static void set_rgb(int r, int g, int b)
{
    gpio_set_level(RGB_RED_PIN,   !r);   /* active-LOW */
    gpio_set_level(RGB_GREEN_PIN, !g);
    gpio_set_level(RGB_BLUE_PIN,  !b);
}

static void cooler_set(bool on)
{
    s_cooler_on = on;
    int lvl = on ? 1 : 0;
    gpio_set_level(COOLER_PIN1, lvl);
    gpio_set_level(COOLER_PIN2, lvl);
    gpio_set_level(COOLER_PIN3, lvl);
    gpio_set_level(COOLER_PIN4, lvl);
    gpio_set_level(COOLER_PIN5, lvl);
    ESP_LOGD(TAG, "Cooler %s", on ? "ON" : "OFF");
}

/* ══════════════════════════════════════════════════════════════════
 * vest_outputs_init()
 * ══════════════════════════════════════════════════════════════════ */

void vest_outputs_init(void)
{
    /* ── RGB LEDs ── */
    gpio_config_t led_cfg = {
        .intr_type    = GPIO_INTR_DISABLE,
        .mode         = GPIO_MODE_OUTPUT,
        .pin_bit_mask = (1ULL << RGB_RED_PIN)
                      | (1ULL << RGB_GREEN_PIN)
                      | (1ULL << RGB_BLUE_PIN),
        .pull_down_en = 0,
        .pull_up_en   = 0,
    };
    ESP_ERROR_CHECK(gpio_config(&led_cfg));
    /* Self-test: R → G → B → off */
    set_rgb(0, 0, 0); vTaskDelay(pdMS_TO_TICKS(100));
    set_rgb(1, 0, 0); vTaskDelay(pdMS_TO_TICKS(200));
    set_rgb(0, 1, 0); vTaskDelay(pdMS_TO_TICKS(200));
    set_rgb(0, 0, 1); vTaskDelay(pdMS_TO_TICKS(200));
    set_rgb(0, 0, 0);
    ESP_LOGI(TAG, "RGB LEDs initialised (GPIO R=%d G=%d B=%d)",
             RGB_RED_PIN, RGB_GREEN_PIN, RGB_BLUE_PIN);

    /* ── Cooler relay pins ── */
    uint64_t relay_mask =
        (1ULL << COOLER_PIN1) | (1ULL << COOLER_PIN2) |
        (1ULL << COOLER_PIN3) | (1ULL << COOLER_PIN4) |
        (1ULL << COOLER_PIN5);
    gpio_config_t relay_cfg = {
        .intr_type    = GPIO_INTR_DISABLE,
        .mode         = GPIO_MODE_OUTPUT,
        .pin_bit_mask = relay_mask,
        .pull_down_en = 0,
        .pull_up_en   = 0,
    };
    ESP_ERROR_CHECK(gpio_config(&relay_cfg));

    /* Boot self-test pulse (500 ms) – confirms relay wiring           */
    ESP_LOGI(TAG, "Boot: cooler relay test pulse 500 ms");
    cooler_set(true);
    vTaskDelay(pdMS_TO_TICKS(500));
    cooler_set(false);

    /* ── Button ── */
    gpio_config_t btn_cfg = {
        .intr_type    = GPIO_INTR_DISABLE,
        .mode         = GPIO_MODE_INPUT,
        .pin_bit_mask = (1ULL << BUTTON_PIN),
        .pull_down_en = 0,
        .pull_up_en   = 1,   /* internal pull-up for GPIO 39           */
    };
    ESP_ERROR_CHECK(gpio_config(&btn_cfg));

    ESP_LOGI(TAG, "Outputs initialised | cooler GPIOs: 47,14,36,1,11 | btn: GPIO %d",
             BUTTON_PIN);
}

/* ══════════════════════════════════════════════════════════════════
 * vest_buzzer_task()  –  400 ms on / 800 ms off pattern
 * ══════════════════════════════════════════════════════════════════ */

void vest_buzzer_task(void *arg)
{
    /* Init LEDC timer */
    ledc_timer_config_t timer_cfg = {
        .speed_mode      = LEDC_MODE_N,
        .timer_num       = LEDC_TIMER_N,
        .duty_resolution = LEDC_DUTY_RES_N,
        .freq_hz         = LEDC_FREQUENCY_N,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer_cfg));

    /* Init LEDC channel */
    ledc_channel_config_t ch_cfg = {
        .speed_mode = LEDC_MODE_N,
        .channel    = LEDC_CHANNEL_N,
        .timer_sel  = LEDC_TIMER_N,
        .intr_type  = LEDC_INTR_DISABLE,
        .gpio_num   = BUZZER_GPIO,
        .duty       = 0,
        .hpoint     = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ch_cfg));

    ESP_LOGI(TAG, "Buzzer LEDC ready (GPIO %d, %d Hz)", BUZZER_GPIO, LEDC_FREQUENCY_N);

    while (1) {
        if (s_buzzer_on) {
            ledc_set_duty(LEDC_MODE_N, LEDC_CHANNEL_N, LEDC_DUTY_ON);
            ledc_update_duty(LEDC_MODE_N, LEDC_CHANNEL_N);
            vTaskDelay(pdMS_TO_TICKS(400));
            ledc_set_duty(LEDC_MODE_N, LEDC_CHANNEL_N, 0);
            ledc_update_duty(LEDC_MODE_N, LEDC_CHANNEL_N);
            vTaskDelay(pdMS_TO_TICKS(800));
        } else {
            vTaskDelay(pdMS_TO_TICKS(200));
        }
    }
}

/* ══════════════════════════════════════════════════════════════════
 * vest_button_task()  –  10 Hz poll, 30 ms debounce
 * ══════════════════════════════════════════════════════════════════ */

void vest_button_task(void *arg)
{
    const TickType_t sample_ticks  = pdMS_TO_TICKS(10);
    const int        debounce_cnt  = 3;   /* 3 × 10 ms = 30 ms          */
    int              stable_cnt    = 0;
    int              last_level    = 1;   /* idle HIGH (pulled up)       */
    bool             latch         = false;

    ESP_LOGI(TAG, "Button task ready (GPIO %d, active-LOW)", BUTTON_PIN);

    while (1) {
        int lvl = gpio_get_level(BUTTON_PIN);

        if (lvl == last_level) {
            if (stable_cnt < debounce_cnt) stable_cnt++;
        } else {
            stable_cnt = 0;
        }

        if (stable_cnt >= debounce_cnt) {
            if (last_level == 0 && !latch) {
                /* Confirmed press: toggle manual override              */
                latch             = true;
                s_manual_toggle   = !s_manual_toggle;
                ESP_LOGI(TAG, "Button press → manual cooler %s",
                         s_manual_toggle ? "ENABLED" : "DISABLED");
            } else if (last_level == 1) {
                latch = false;
            }
        }

        last_level = lvl;
        vTaskDelay(sample_ticks);
    }
}

/* ══════════════════════════════════════════════════════════════════
 * vest_control_task()  –  1 Hz alert and output driver
 * ══════════════════════════════════════════════════════════════════ */

void vest_control_task(void *arg)
{
    ESP_LOGI(TAG, "Control task started (1 Hz)");

    while (1) {
        float temp_c = vest_mlx90614_read_temp_c();
        int   bpm    = vest_get_bpm();

        bool gps_on       = false;
        bool cooler_auto  = false;

        /* ── Classify alert level → set outputs ── */
        if (temp_c > TEMP_CRITICAL) {
            set_rgb(1, 0, 0);        /* RED   */
            s_buzzer_on = true;
            gps_on      = true;
            cooler_auto = true;
            ESP_LOGE(TAG, "CRITICAL: Temp=%.2f°C HR=%d | GPS ON buzzer ON",
                     temp_c, bpm);
        } else if (temp_c >= TEMP_WARNING) {
            set_rgb(0, 0, 1);        /* BLUE  */
            s_buzzer_on = false;
            gps_on      = true;
            cooler_auto = true;
            ESP_LOGW(TAG, "WARNING:  Temp=%.2f°C HR=%d | GPS ON",
                     temp_c, bpm);
        } else {
            set_rgb(0, 1, 0);        /* GREEN */
            s_buzzer_on = false;
            gps_on      = false;
            cooler_auto = false;
            ESP_LOGI(TAG, "NORMAL:   Temp=%.2f°C HR=%d | GPS OFF",
                     temp_c, bpm);
        }

        /* ── Cooler: auto OR manual override ── */
        cooler_set(cooler_auto || s_manual_toggle);

        /* ── GPS state flag (used by espnow_send_task) ── */
        s_gps_active_flag = gps_on;

        /* ── GPS reading refresh (stored in gps_vest module) ── */
        gps_update(gps_on);

        vTaskDelay(pdMS_TO_TICKS(1000));   /* 1 Hz */
    }
}

/* ══════════════════════════════════════════════════════════════════
 * Public getters
 * ══════════════════════════════════════════════════════════════════ */

bool cooler_is_on(void)      { return s_cooler_on;        }
bool vest_gps_active(void)   { return s_gps_active_flag;  }
