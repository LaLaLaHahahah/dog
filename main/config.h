#pragma once
/*
 * 全局配置（P0）。
 * 带【待确认】的项，回家后按实际接线/硬件改这里，再重新编译。
 */
#include <stdint.h>

/* 关节数：业务/动作/步态层一律用此宏，不得硬编码 4（§7.9） */
#define ROBOT_JOINT_COUNT 4

/* ---- I2C / PCA9685（§7.4，引脚 H3【待确认】）---- */
#define I2C_MASTER_SDA_IO   8      /* SDA GPIO【待确认】 */
#define I2C_MASTER_SCL_IO   9      /* SCL GPIO【待确认】 */
#define I2C_MASTER_FREQ_HZ  100000 /* 100kHz，稳妥；PCA9685 支持到 1MHz */
#define PCA9685_ADDR        0x40   /* 地址引脚 A0–A5 全接地时的默认地址【待确认 H4】 */
#define PCA9685_OSC_FREQ    25000000UL /* 内部 25MHz 振荡 */
#define PCA9685_PWM_FREQ    50     /* MG90S 用 50Hz */

/* ---- 绝对脉宽硬保护（D6，代码级常量，不可串口修改，【建议值，待实测】）---- */
#define HARD_MIN_US 500
#define HARD_MAX_US 2500

/* ---- 校准模式（§4.2，【建议值 30°/s】）---- */
#define CALIB_SPEED_DEG_PER_S 30.0f

/* ---- 控制周期（§8.0 既定 20ms / 50Hz）---- */
#define CONTROL_PERIOD_MS 20
