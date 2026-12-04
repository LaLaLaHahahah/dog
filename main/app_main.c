#include <stdio.h>
#include "esp_log.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "config.h"
#include "control/servo_controller.h"
#include "control/control_task.h"
#include "input/serial_console.h"
#include "storage/robot_config.h"

#define TAG "app"

void app_main(void) {
    ESP_LOGI(TAG, "dog P1 boot");

    /* NVS 初始化（配置存储 §7.7） */
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        err = nvs_flash_init();
    }

    /* §7.7 上电序列：
     * 1) I2C + PCA9685 探测（失败 → E15）  2) 全部无脉冲
     * 3) 载入配置（先默认，再覆盖已存）  4) 安全姿态 = 中位 */
    ServoConfig def[ROBOT_JOINT_COUNT];
    servo_get_default_config(def);
    err = servo_init(def);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "servo init failed (E15): %s", esp_err_to_name(err));
        for (;;) {
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }

    /* 覆盖已存配置；失败（无/版本/CRC 不符）保持默认 */
    if (robot_config_load() != ESP_OK) {
        ESP_LOGI(TAG, "no valid saved config, using defaults");
    }

    /* 启动控制任务 → 使能全部（输出中位） → 串口控制台 */
    if (control_task_start() != ESP_OK) {
        ESP_LOGE(TAG, "control task start failed");
    }
    for (int i = 0; i < ROBOT_JOINT_COUNT; i++) {
        servo_enable(i);
    }
    if (serial_console_start() != ESP_OK) {
        ESP_LOGE(TAG, "console start failed");
    }

    ESP_LOGI(TAG, "boot done, ready");
}
