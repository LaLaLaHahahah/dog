#pragma once
#include "esp_err.h"
#include "config.h"
#include "control/servo_controller.h"

/* §5.4 RobotConfig：P1 仅实现 servos + motion_speed；
 * gait / blink_interval_ms / display_brightness 在 P4/P5 补充。 */
typedef struct {
    ServoConfig servos[ROBOT_JOINT_COUNT];
    float motion_speed;
} RobotConfig;

esp_err_t robot_config_save(void);   /* 唯一触发写 NVS 的入口（§5.4/§7.7） */
esp_err_t robot_config_load(void);   /* 读 NVS + 版本/CRC 校验，失败保持当前（默认） */
esp_err_t robot_config_reset(void);  /* 清除 NVS + 回默认配置 */
