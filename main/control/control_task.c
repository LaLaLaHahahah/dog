#include "control_task.h"
#include "servo_controller.h"
#include "config.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define CONTROL_TASK_STACK 4096 /* §7.6 建议 ≥4096B */
#define CONTROL_TASK_PRIO  5

static void control_task_fn(void *arg) {
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(CONTROL_PERIOD_MS);
    for (;;) {
        servo_tick();
        vTaskDelayUntil(&last, period);
    }
}

esp_err_t control_task_start(void) {
    BaseType_t r = xTaskCreate(control_task_fn, "control",
                               CONTROL_TASK_STACK, NULL, CONTROL_TASK_PRIO, NULL);
    return (r == pdPASS) ? ESP_OK : ESP_ERR_NO_MEM;
}
