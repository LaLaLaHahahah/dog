#pragma once
#include "esp_err.h"

/* 启动控制任务（20ms 周期，唯一更新舵机输出的任务，§7.3） */
esp_err_t control_task_start(void);
