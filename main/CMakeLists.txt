idf_component_register(
    SRCS
        "app_main.c"
        "hardware/pca9685.c"
        "control/servo_controller.c"
        "control/control_task.c"
        "input/serial_console.c"
    INCLUDE_DIRS "."
    # driver：提供 I2C master（driver/i2c_master.h）。
    # 若你的 ESP-IDF 版本（5.3+）提示 driver 组件弃用/缺失，改成 esp_driver_i2c 即可。
    REQUIRES driver
)
