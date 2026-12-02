#include <stdio.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "config.h"
#include "control/servo_controller.h"
#include "control/control_task.h"
#include "input/serial_console.h"

#define TAG "app"

/* P0 默认 ServoConfig（MG90S 标称 500–2500µs / 0–180°）。
 * §7.4：安全角度范围须实测标定，不得假设 0–180 全部可达；P1 校准后再改。 */
#define DEFAULT_SERVO(ch) { \
    .channel = (ch), .center_angle = 90.0f, .offset = 0.0f, .direction = 1, \
    .min_angle = 0.0f, .max_angle = 180.0f, .max_speed = 180.0f, \
    .min_pulse_us = 500, .max_pulse_us = 2500 }

static const ServoConfig s_default_cfg[ROBOT_JOINT_COUNT] = {
    DEFAULT_SERVO(0), DEFAULT_SERVO(1), DEFAULT_SERVO(2), DEFAULT_SERVO(3),
};

void app_main(void) {
    ESP_LOGI(TAG, "dog P0 boot");

    /* §7.7 上电/复位序列：
     * 1) 初始化 I2C + 探测 PCA9685（失败 → E15）
     * 2) 全部通道无脉冲（抑制输出）
     * 3) 载入配置（P0 用默认；NVS 校准在 P1）
     * 4) 安全姿态 = 中位（servo_init 已把 commanded/target 置 center）
     */
    esp_err_t err = servo_init(s_default_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "servo init failed (E15): %s", esp_err_to_name(err));
        for (;;) {
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }

    /* 5) 启动控制任务（20ms tick；此刻全部失能 → 无脉冲） */
    err = control_task_start();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "control task start failed: %s", esp_err_to_name(err));
    }

    /* 6) 使能全部 → 输出中位（默认姿态，经限速） */
    for (int i = 0; i < ROBOT_JOINT_COUNT; i++) {
        servo_enable(i);
    }

    /* 7) 串口控制台 */
    err = serial_console_start();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "console start failed: %s", esp_err_to_name(err));
    }

    ESP_LOGI(TAG, "boot done, ready");
}
