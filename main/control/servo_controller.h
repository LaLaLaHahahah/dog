#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

/* 单舵机配置（§5.1，字段语义见 REQUIREMENTS.md） */
typedef struct {
    uint8_t  channel;       /* PCA9685 通道 0–15 */
    float    center_angle;  /* 机械中位（°） */
    float    offset;        /* 零点偏移（°） */
    int8_t   direction;     /* +1 或 -1 */
    float    min_angle;     /* 逻辑域最小允许角度（°） */
    float    max_angle;     /* 逻辑域最大允许角度（°） */
    float    max_speed;     /* 单舵机硬上限（°/s） */
    uint16_t min_pulse_us;  /* 最小 PWM 脉宽（µs） */
    uint16_t max_pulse_us;  /* 最大 PWM 脉宽（µs） */
} ServoConfig;

/* 填充默认配置（MG90S 标称 500–2500µs / 0–180°；§7.4 实测后再改） */
void servo_get_default_config(ServoConfig *out);

/* 初始化：探测 PCA9685、全部无脉冲、校验并载入配置、状态回中位（§7.7 前半段） */
esp_err_t servo_init(const ServoConfig *cfg);

/* 写内存目标（两段式第一段），由 Control Task 下一 tick 统一限速→输出（§5.1） */
esp_err_t servo_set_angle(uint8_t id, float angle);

/* 四通道目标同一 tick 生效（V1.0 便捷接口，内部按 ROBOT_JOINT_COUNT==4 展开） */
esp_err_t servo_set_all(float a0, float a1, float a2, float a3);

/* 失能/使能（§5.1 冻结语义） */
esp_err_t servo_disable(uint8_t id);
esp_err_t servo_enable(uint8_t id);

/* 读当前指令位置（rate-limited 后的实际输出角，非真实机械角，§5.1） */
esp_err_t servo_get_current(uint8_t id, float *out);

/* 读/写单路配置（set 不重置位姿，供 offset/direction/limit 编辑） */
esp_err_t servo_get_config(uint8_t id, ServoConfig *out);
esp_err_t servo_set_config(uint8_t id, const ServoConfig *cfg);

/* 读/写全量配置（set_all 重置位姿到各自中位，供 load/reset） */
esp_err_t servo_get_all_config(ServoConfig *out);
esp_err_t servo_set_all_config(const ServoConfig *cfg);

/* 全局速度缩放 0–1（D5，默认 1.0） */
esp_err_t servo_set_motion_speed(float speed);
esp_err_t servo_get_motion_speed(float *out);

/* 校准模式（§4.2，生产者=MANUAL）：enter 解除该舵机逻辑限幅 + 降速；
 * step 按 ±deg 步进（默认 1°）；exit 回安全姿态。 */
esp_err_t servo_calib_enter(uint8_t id);
esp_err_t servo_calib_step(uint8_t id, float deg);
esp_err_t servo_calib_exit(void);
esp_err_t servo_calib_state(bool *active, uint8_t *id);

/* Control Task 每 20ms 调用一次：限速 + 映射 + 写 PWM（两段式第二段，唯一输出点） */
void servo_tick(void);
