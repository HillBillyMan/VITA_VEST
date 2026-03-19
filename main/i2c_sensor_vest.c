/*
 * i2c_sensor_vest.c  –  MAX30102 (heart rate) + MLX90614 (body temperature)
 *
 * MAX30102 : Reads the IR FIFO.  A first-order IIR high-pass filter removes
 *            the DC component; a zero-crossing peak detector measures the
 *            inter-beat interval and converts it to BPM.
 *            Finger detection is hysteresis-based on the DC IR magnitude.
 *
 * MLX90614 : Single-shot read of the TOBJ1 object temperature register.
 *            Raw 16-bit word is converted to °C using the Melexis formula:
 *              T_Celsius = (raw × 0.02) − 273.15
 */

#include "i2c_sensor_vest.h"

#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_err.h"

static const char *TAG = "i2c_sensor_vest";

/* ── I2C bus config ───────────────────────────────────────────────── */
#define I2C_SDA_GPIO          GPIO_NUM_21
#define I2C_SCL_GPIO          GPIO_NUM_12
#define I2C_MASTER_TIMEOUT_MS 1000

/* ── MAX30102 register map ────────────────────────────────────────── */
#define MAX30102_ADDR          0x57
#define MAX30102_REG_MODE      0x09
#define MAX30102_REG_SPO2      0x0A
#define MAX30102_REG_LED1_PA   0x0C
#define MAX30102_REG_LED2_PA   0x0D
#define MAX30102_REG_FIFO_DATA 0x07

/* ── MLX90614 register map ────────────────────────────────────────── */
#define MLX90614_ADDR   0x5A
#define MLX90614_TOBJ1  0x07

/* ── Finger detection thresholds (DC IR counts) ──────────────────── */
#define FINGER_ON_THRESH  50000.0f
#define FINGER_OFF_THRESH 45000.0f

/* ── Module state ─────────────────────────────────────────────────── */
static i2c_master_bus_handle_t s_bus        = NULL;
static i2c_master_dev_handle_t s_max30102   = NULL;
static i2c_master_dev_handle_t s_mlx90614   = NULL;

static volatile int s_current_bpm = 0;

/* ══════════════════════════════════════════════════════════════════
 * I2C bus + device init
 * ══════════════════════════════════════════════════════════════════ */

void vest_i2c_init(void)
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port                    = I2C_NUM_0,
        .sda_io_num                  = I2C_SDA_GPIO,
        .scl_io_num                  = I2C_SCL_GPIO,
        .clk_source                  = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt           = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &s_bus));

    /* MAX30102 device */
    i2c_device_config_t max_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = MAX30102_ADDR,
        .scl_speed_hz    = 100000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(s_bus, &max_cfg, &s_max30102));

    /* MLX90614 device */
    i2c_device_config_t mlx_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = MLX90614_ADDR,
        .scl_speed_hz    = 100000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(s_bus, &mlx_cfg, &s_mlx90614));

    ESP_LOGI(TAG, "I2C bus ready (SDA=%d SCL=%d) | MAX30102 + MLX90614",
             I2C_SDA_GPIO, I2C_SCL_GPIO);
}

/* ══════════════════════════════════════════════════════════════════
 * MAX30102 helpers
 * ══════════════════════════════════════════════════════════════════ */

static esp_err_t max30102_write_reg(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = {reg, val};
    return i2c_master_transmit(s_max30102, buf, sizeof(buf),
                                I2C_MASTER_TIMEOUT_MS);
}

static esp_err_t max30102_read_ir(uint32_t *out_ir)
{
    uint8_t reg  = MAX30102_REG_FIFO_DATA;
    uint8_t data[6];
    esp_err_t err = i2c_master_transmit_receive(s_max30102, &reg, 1,
                                                 data, sizeof(data),
                                                 I2C_MASTER_TIMEOUT_MS);
    if (err != ESP_OK) return err;

    /* Bytes 0-2 = RED channel, bytes 3-5 = IR channel (18-bit, MSBs first) */
    *out_ir = ((uint32_t)(data[3] & 0x03) << 16)
            | ((uint32_t) data[4]          <<  8)
            |  (uint32_t) data[5];
    return ESP_OK;
}

void vest_max30102_init(void)
{
    max30102_write_reg(MAX30102_REG_MODE, 0x40);  /* software reset      */
    vTaskDelay(pdMS_TO_TICKS(10));
    max30102_write_reg(MAX30102_REG_MODE, 0x03);  /* SpO2 mode           */
    max30102_write_reg(MAX30102_REG_SPO2, 0x4F);  /* 100 Hz, 18-bit ADC */
    max30102_write_reg(MAX30102_REG_LED1_PA, 0x80); /* RED  ~25 mA       */
    max30102_write_reg(MAX30102_REG_LED2_PA, 0x80); /* IR   ~25 mA       */
    ESP_LOGI(TAG, "MAX30102 initialised (SpO2 mode, 100 Hz, 18-bit)");
}

/* ══════════════════════════════════════════════════════════════════
 * HR peak-detection task (100 Hz poll → BPM estimate)
 * ══════════════════════════════════════════════════════════════════ */

void vest_hr_task(void *arg)
{
    float dc_ir        = 0.0f;
    const float alpha  = 0.95f;   /* IIR DC-tracking coefficient        */
    float prev_ir_ac   = 0.0f;
    float last_rel     = 0.0f;
    int   last_peak_ms = 0;
    bool  finger_on    = false;

    while (1) {
        uint32_t ir_raw;
        if (max30102_read_ir(&ir_raw) == ESP_OK) {

            /* ── DC tracking ── */
            dc_ir = alpha * dc_ir + (1.0f - alpha) * (float)ir_raw;
            float ir_ac = (float)ir_raw - dc_ir;
            float rel   = ir_ac / (dc_ir + 1.0f);   /* relative AC amplitude */

            /* ── Finger on/off hysteresis ── */
            if (!finger_on && dc_ir > FINGER_ON_THRESH) {
                finger_on = true;
                ESP_LOGI(TAG, "Finger detected – HR measurement active");
            } else if (finger_on && dc_ir < FINGER_OFF_THRESH) {
                finger_on       = false;
                s_current_bpm   = 0;
                ESP_LOGI(TAG, "Finger removed – HR=0");
            }

            if (finger_on) {
                bool    rising = (ir_ac > prev_ir_ac);
                int     now_ms = (int)(xTaskGetTickCount() *
                                 (1000 / configTICK_RATE_HZ));
                const float THRESH = 0.0001f;

                /* Detect falling edge past threshold = heartbeat peak  */
                if (last_rel > THRESH && rel <= THRESH && !rising) {
                    int dt = now_ms - last_peak_ms;
                    if (dt > 300 && dt < 2000) {          /* 30–200 BPM */
                        s_current_bpm = (int)(60000.0f / dt + 0.5f);
                        ESP_LOGI(TAG, "HR=%d BPM (dt=%d ms)",
                                 s_current_bpm, dt);
                    }
                    last_peak_ms = now_ms;
                }

                prev_ir_ac = ir_ac;
                last_rel   = rel;

            } else {
                /* Periodically log "no finger" to aid debugging        */
                static TickType_t s_last_nofinger = 0;
                TickType_t now = xTaskGetTickCount();
                if ((now - s_last_nofinger) > pdMS_TO_TICKS(1000)) {
                    ESP_LOGD(TAG, "No finger – DC IR=%.0f", dc_ir);
                    s_last_nofinger = now;
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(10));   /* 100 Hz */
    }
}

/* ══════════════════════════════════════════════════════════════════
 * Public getter
 * ══════════════════════════════════════════════════════════════════ */

int vest_get_bpm(void)
{
    return s_current_bpm;
}

/* ══════════════════════════════════════════════════════════════════
 * MLX90614 – single-shot temperature read
 * ══════════════════════════════════════════════════════════════════ */

float vest_mlx90614_read_temp_c(void)
{
    uint8_t reg = MLX90614_TOBJ1;
    uint8_t buf[3];   /* [0]=LSB, [1]=MSB, [2]=PEC (ignored) */

    esp_err_t err = i2c_master_transmit_receive(s_mlx90614, &reg, 1,
                                                 buf, sizeof(buf),
                                                 I2C_MASTER_TIMEOUT_MS);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "MLX90614 read failed: %s", esp_err_to_name(err));
        return 0.0f;
    }

    uint16_t raw = (uint16_t)buf[0] | ((uint16_t)buf[1] << 8);
    return (raw * 0.02f) - 273.15f;
}
