#pragma once
#include <stdint.h>
#include "esp_err.h"

/* PCA9685 12 位计数域 bit12 = "always off"（无脉冲输出），用于舵机失能 */
#define PCA9685_FULL_OFF 0x1000

/* 初始化 I2C 主机总线 + PCA9685（探测在位、50Hz）。
 * 失败（含探测不到芯片）返回非 ESP_OK（E15）。 */
esp_err_t pca9685_init(void);

/* 设置单个通道的 PWM：on/off 为 12 位计数。
 * 舵机用法：on=0，off = pulse_us * 4096 / period_us。
 * 失能用法：on=0，off = PCA9685_FULL_OFF。 */
esp_err_t pca9685_set_pwm(uint8_t channel, uint16_t on, uint16_t off);

/* 全部 16 通道置为无脉冲（§7.7 上电抑制输出） */
esp_err_t pca9685_all_off(void);
