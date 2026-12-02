#include "pca9685.h"
#include "config.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define TAG "pca9685"

/* 寄存器地址 */
#define PCA9685_MODE1          0x00
#define PCA9685_MODE2          0x01
#define PCA9685_PRESCALE       0xFE
#define PCA9685_LED0_ON_L      0x06
#define PCA9685_ALL_LED_ON_L   0xFA
#define PCA9685_ALL_LED_OFF_L  0xFC

#define PCA9685_MODE1_SLEEP    0x10
#define PCA9685_MODE1_RESTART  0x80

static i2c_master_bus_handle_t s_bus = NULL;
static i2c_master_dev_handle_t s_dev = NULL;

static esp_err_t write8(uint8_t reg, uint8_t val) {
    uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(s_dev, buf, sizeof(buf), -1);
}

static esp_err_t read8(uint8_t reg, uint8_t *val) {
    return i2c_master_transmit_receive(s_dev, &reg, 1, val, 1, -1);
}

esp_err_t pca9685_init(void) {
    i2c_master_bus_config_t bus_cfg = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = I2C_NUM_0,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    esp_err_t err = i2c_new_master_bus(&bus_cfg, &s_bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2c master bus init failed: %s", esp_err_to_name(err));
        return err;
    }

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = PCA9685_ADDR,
        .scl_speed_hz = I2C_MASTER_FREQ_HZ,
    };
    err = i2c_master_bus_add_device(s_bus, &dev_cfg, &s_dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2c add device failed: %s", esp_err_to_name(err));
        return err;
    }

    /* 探测：PCA9685 无 whoami 寄存器，读 MODE1 有 ACK 即认为在位（E15） */
    uint8_t probe = 0;
    err = read8(PCA9685_MODE1, &probe);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "PCA9685 not found (E15): %s", esp_err_to_name(err));
        return ESP_ERR_NOT_FOUND;
    }

    /* 初始化：MODE2 totem-pole；睡眠下写 prescale=50Hz；唤醒 + 重启 */
    write8(PCA9685_MODE1, 0x00);
    write8(PCA9685_MODE2, 0x04); /* OUTDRV totem-pole */

    float f = (float)PCA9685_OSC_FREQ / (4096.0f * (float)PCA9685_PWM_FREQ);
    uint8_t prescale = (uint8_t)(f - 1.0f + 0.5f); /* round(f) - 1 */
    ESP_LOGI(TAG, "prescale=%u (target %.2f Hz)", prescale,
             (float)PCA9685_OSC_FREQ / (4096.0f * (float)(prescale + 1)));

    write8(PCA9685_MODE1, PCA9685_MODE1_SLEEP);
    write8(PCA9685_PRESCALE, prescale);
    write8(PCA9685_MODE1, 0x00); /* 唤醒 */
    vTaskDelay(pdMS_TO_TICKS(5));
    write8(PCA9685_MODE1, PCA9685_MODE1_RESTART);

    pca9685_all_off();
    ESP_LOGI(TAG, "PCA9685 init ok @0x%02x", PCA9685_ADDR);
    return ESP_OK;
}

esp_err_t pca9685_set_pwm(uint8_t channel, uint16_t on, uint16_t off) {
    if (channel >= 16) {
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t base = (uint8_t)(PCA9685_LED0_ON_L + 4 * channel);
    esp_err_t err;
    err = write8(base,     (uint8_t)(on & 0xFF));
    if (err != ESP_OK) return err;
    err = write8(base + 1, (uint8_t)(on >> 8));
    if (err != ESP_OK) return err;
    err = write8(base + 2, (uint8_t)(off & 0xFF));
    if (err != ESP_OK) return err;
    err = write8(base + 3, (uint8_t)(off >> 8));
    return err;
}

esp_err_t pca9685_all_off(void) {
    esp_err_t err;
    err = write8(PCA9685_ALL_LED_ON_L, 0x00);
    if (err != ESP_OK) return err;
    err = write8(PCA9685_ALL_LED_ON_L + 1, 0x00);
    if (err != ESP_OK) return err;
    err = write8(PCA9685_ALL_LED_OFF_L, 0x00);
    if (err != ESP_OK) return err;
    err = write8(PCA9685_ALL_LED_OFF_L + 1, 0x10); /* bit12 = always off */
    return err;
}
