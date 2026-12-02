#pragma once
#include "esp_err.h"

/* 启动串口控制台（Input Task，事件驱动，§7.3） */
esp_err_t serial_console_start(void);
