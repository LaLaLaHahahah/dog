#include "robot_config.h"
#include <string.h>
#include "nvs.h"
#include "nvs_flash.h"
#include "esp_log.h"

#define TAG "cfg"
#define NVS_NAMESPACE  "dog"
#define NVS_KEY_CONFIG "robot_config"
#define CONFIG_VERSION 1

/* NVS 存储布局：version + crc（覆盖 payload）+ RobotConfig */
typedef struct {
    uint32_t version;
    uint32_t crc;
    RobotConfig payload;
} StoredConfig;

/* CRC32（IEEE 802.3，poly 0xEDB88320，自包含避免 ROM 头文件差异） */
static uint32_t crc32(const uint8_t *data, size_t len) {
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) {
            if (crc & 1u) {
                crc = (crc >> 1) ^ 0xEDB88320u;
            } else {
                crc >>= 1;
            }
        }
    }
    return ~crc;
}

static void fill_payload(RobotConfig *rc) {
    servo_get_all_config(rc->servos);
    servo_get_motion_speed(&rc->motion_speed);
}

static esp_err_t apply_payload(const RobotConfig *rc) {
    esp_err_t e = servo_set_all_config(rc->servos);
    if (e != ESP_OK) return e;
    return servo_set_motion_speed(rc->motion_speed);
}

esp_err_t robot_config_save(void) {
    StoredConfig sc;
    memset(&sc, 0, sizeof(sc));   /* 清零保证 padding 确定，CRC 稳定 */
    sc.version = CONFIG_VERSION;
    fill_payload(&sc.payload);
    sc.crc = crc32((const uint8_t *)&sc.payload, sizeof(sc.payload));

    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nvs open failed: %s", esp_err_to_name(err));
        return err;
    }
    err = nvs_set_blob(h, NVS_KEY_CONFIG, &sc, sizeof(sc));
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    return err;
}

esp_err_t robot_config_load(void) {
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &h);
    if (err != ESP_OK) {
        return err;   /* 命名空间不存在 / 未初始化 → 用默认 */
    }

    StoredConfig sc;
    size_t len = sizeof(sc);
    err = nvs_get_blob(h, NVS_KEY_CONFIG, &sc, &len);
    nvs_close(h);
    if (err != ESP_OK) {
        return err;   /* 无存储 → 默认 */
    }
    if (len != sizeof(sc)) {
        ESP_LOGW(TAG, "stored size mismatch");
        return ESP_FAIL;
    }
    if (sc.version != CONFIG_VERSION) {
        ESP_LOGW(TAG, "version mismatch (%lu)", (unsigned long)sc.version);
        return ESP_FAIL;
    }
    if (sc.crc != crc32((const uint8_t *)&sc.payload, sizeof(sc.payload))) {
        ESP_LOGW(TAG, "CRC mismatch");
        return ESP_FAIL;
    }
    return apply_payload(&sc.payload);
}

esp_err_t robot_config_reset(void) {
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err == ESP_OK) {
        nvs_erase_key(h, NVS_KEY_CONFIG);
        nvs_commit(h);
        nvs_close(h);
    }

    /* 回默认配置 */
    ServoConfig def[ROBOT_JOINT_COUNT];
    servo_get_default_config(def);
    servo_set_all_config(def);
    servo_set_motion_speed(1.0f);
    return ESP_OK;
}
