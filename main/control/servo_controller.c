#include "servo_controller.h"
#include "config.h"
#include "hardware/pca9685.h"
#include <math.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_log.h"

#define TAG "servo"

/* servo_set_all 四参数接口仅用于 ROBOT_JOINT_COUNT==4（§7.9） */
_Static_assert(ROBOT_JOINT_COUNT == 4, "servo_set_all 四参数接口仅用于 ROBOT_JOINT_COUNT == 4");

static ServoConfig s_cfg[ROBOT_JOINT_COUNT];
static float s_target[ROBOT_JOINT_COUNT];     /* 两段式第一段：上层写入的目标角 */
static float s_commanded[ROBOT_JOINT_COUNT];  /* 两段式第二段：限速后的实际输出角 */
static bool  s_enabled[ROBOT_JOINT_COUNT];
static float s_motion_speed = 1.0f;

static SemaphoreHandle_t s_mutex = NULL;

/* ---- 配置校验（§4.1 冻结规则，不满足回退默认并记日志） ---- */
static bool config_valid(const ServoConfig *c) {
    if (c == NULL) return false;
    if (!(c->min_angle < c->max_angle)) return false;
    if (!(c->min_pulse_us < c->max_pulse_us)) return false;
    if (c->direction != 1 && c->direction != -1) return false;
    if (!isfinite(c->center_angle) || !isfinite(c->offset) ||
        !isfinite(c->min_angle) || !isfinite(c->max_angle) ||
        !isfinite(c->max_speed)) {
        return false;
    }
    float ctr = c->center_angle + c->offset;
    if (!(ctr >= c->min_angle && ctr <= c->max_angle)) return false;
    return true;
}

/* ---- 角度→脉宽映射（§4.1 冻结公式 M3） ---- */
static uint16_t map_angle_to_pulse(const ServoConfig *c, float angle) {
    float pulse_center = ((float)c->min_pulse_us + (float)c->max_pulse_us) / 2.0f;
    float us_per_deg = ((float)c->max_pulse_us - (float)c->min_pulse_us) /
                       (c->max_angle - c->min_angle);
    float a = angle;
    if (a < c->min_angle) a = c->min_angle;   /* 逻辑域限幅 */
    if (a > c->max_angle) a = c->max_angle;

    float pulse_raw = pulse_center + (float)c->direction *
                      (a - c->center_angle + c->offset) * us_per_deg;
    if (!isfinite(pulse_raw)) {
        pulse_raw = pulse_center;              /* NaN/Inf 保护：回退中心脉宽 */
    }
    if (pulse_raw < (float)HARD_MIN_US) pulse_raw = (float)HARD_MIN_US;  /* 绝对硬保护 D6 */
    if (pulse_raw > (float)HARD_MAX_US) pulse_raw = (float)HARD_MAX_US;
    return (uint16_t)(pulse_raw + 0.5f); /* 正值四舍五入，避免 lroundf 的 libm 依赖 */
}

/* 脉宽(µs) → PCA9685 12 位计数（period = 1000000/freq µs / 4096 步） */
static uint16_t pulse_us_to_count(uint16_t pulse_us) {
    const uint32_t period_us = 1000000UL / (uint32_t)PCA9685_PWM_FREQ;
    return (uint16_t)(((uint32_t)pulse_us * 4096UL) / period_us);
}

/* ---- 初始化 ---- */
esp_err_t servo_init(const ServoConfig *cfg) {
    if (cfg == NULL) return ESP_ERR_INVALID_ARG;

    esp_err_t err = pca9685_init();
    if (err != ESP_OK) return err;

    pca9685_all_off();

    for (int i = 0; i < ROBOT_JOINT_COUNT; i++) {
        if (!config_valid(&cfg[i])) {
            ESP_LOGE(TAG, "invalid ServoConfig for servo %d", i);
            return ESP_ERR_INVALID_ARG;
        }
        s_cfg[i] = cfg[i];
    }

    s_motion_speed = 1.0f;
    for (int i = 0; i < ROBOT_JOINT_COUNT; i++) {
        s_target[i] = s_cfg[i].center_angle;
        s_commanded[i] = s_cfg[i].center_angle;
        s_enabled[i] = false;   /* 上电先失能，boot 完成后使能 */
    }

    if (s_mutex == NULL) {
        s_mutex = xSemaphoreCreateMutex();
        if (s_mutex == NULL) return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

/* ---- 两段式第一段：写目标 ---- */
esp_err_t servo_set_angle(uint8_t id, float angle) {
    if (id >= ROBOT_JOINT_COUNT) return ESP_ERR_INVALID_ARG;
    if (!isfinite(angle)) return ESP_ERR_INVALID_ARG;

    xSemaphoreTake(s_mutex, portMAX_DELAY);
    s_target[id] = angle;
    xSemaphoreGive(s_mutex);
    return ESP_OK;
}

esp_err_t servo_set_all(float a0, float a1, float a2, float a3) {
    float a[ROBOT_JOINT_COUNT] = { a0, a1, a2, a3 };
    for (int i = 0; i < ROBOT_JOINT_COUNT; i++) {
        if (!isfinite(a[i])) return ESP_ERR_INVALID_ARG;
    }
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    for (int i = 0; i < ROBOT_JOINT_COUNT; i++) {
        s_target[i] = a[i];
    }
    xSemaphoreGive(s_mutex);
    return ESP_OK;
}

/* ---- 使能 / 失能 ---- */
esp_err_t servo_disable(uint8_t id) {
    if (id >= ROBOT_JOINT_COUNT) return ESP_ERR_INVALID_ARG;
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    s_enabled[id] = false;
    xSemaphoreGive(s_mutex);
    return ESP_OK;
}

esp_err_t servo_enable(uint8_t id) {
    if (id >= ROBOT_JOINT_COUNT) return ESP_ERR_INVALID_ARG;
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    s_enabled[id] = true;
    xSemaphoreGive(s_mutex);
    return ESP_OK;
}

/* ---- 读取 ---- */
esp_err_t servo_get_current(uint8_t id, float *out) {
    if (id >= ROBOT_JOINT_COUNT || out == NULL) return ESP_ERR_INVALID_ARG;
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    *out = s_commanded[id];
    xSemaphoreGive(s_mutex);
    return ESP_OK;
}

esp_err_t servo_get_config(uint8_t id, ServoConfig *out) {
    if (id >= ROBOT_JOINT_COUNT || out == NULL) return ESP_ERR_INVALID_ARG;
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    *out = s_cfg[id];
    xSemaphoreGive(s_mutex);
    return ESP_OK;
}

esp_err_t servo_set_motion_speed(float speed) {
    if (!isfinite(speed) || speed < 0.0f || speed > 1.0f) {
        return ESP_ERR_INVALID_ARG;
    }
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    s_motion_speed = speed;
    xSemaphoreGive(s_mutex);
    return ESP_OK;
}

/* ---- 两段式第二段：Control Task 每 tick 调用（唯一输出点） ---- */
void servo_tick(void) {
    const float dt = (float)CONTROL_PERIOD_MS / 1000.0f;

    xSemaphoreTake(s_mutex, portMAX_DELAY);
    for (int i = 0; i < ROBOT_JOINT_COUNT; i++) {
        if (!s_enabled[i]) {
            /* 失能：保持无脉冲（释放力矩） */
            pca9685_set_pwm(s_cfg[i].channel, 0, PCA9685_FULL_OFF);
            continue;
        }

        /* 每 tick 增量限速：Δ ≤ max_speed × motion_speed × tick（§4.1/§8.0） */
        float max_delta = s_cfg[i].max_speed * s_motion_speed * dt;
        float delta = s_target[i] - s_commanded[i];
        if (delta > max_delta) {
            delta = max_delta;
        } else if (delta < -max_delta) {
            delta = -max_delta;
        }
        s_commanded[i] += delta;

        /* 映射 + 输出 */
        uint16_t pulse = map_angle_to_pulse(&s_cfg[i], s_commanded[i]);
        uint16_t off_count = pulse_us_to_count(pulse);
        pca9685_set_pwm(s_cfg[i].channel, 0, off_count);
    }
    xSemaphoreGive(s_mutex);
}
