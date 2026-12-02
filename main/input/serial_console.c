#include "serial_console.h"
#include "servo_controller.h"
#include "config.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define TAG "console"
#define LINE_MAX 128
#define INPUT_TASK_STACK 4096
#define INPUT_TASK_PRIO  3

static void print_help(void) {
    printf(
        "commands:\n"
        "  help                       this list\n"
        "  set <id> <angle>           set target angle (id 0-3, deg)\n"
        "  setall <a0> <a1> <a2> <a3> set all four in one tick\n"
        "  enable <id> / disable <id> enable/release a servo\n"
        "  speed <0..1>               global motion_speed (D5)\n"
        "  sweep <id>                 demo: sweep min<->max then center\n"
        "  status                     print commanded angles\n");
}

static void cmd_help(int argc, char **argv) {
    (void)argc; (void)argv;
    print_help();
}

static void cmd_set(int argc, char **argv) {
    if (argc < 3) { printf("usage: set <id> <angle>\n"); return; }
    int id = atoi(argv[1]);
    float a = strtof(argv[2], NULL);
    esp_err_t err = servo_set_angle((uint8_t)id, a);
    if (err != ESP_OK) printf("set failed: %s\n", esp_err_to_name(err));
    else printf("ok: servo %d -> %.1f deg\n", id, a);
}

static void cmd_setall(int argc, char **argv) {
    if (argc < 5) { printf("usage: setall <a0> <a1> <a2> <a3>\n"); return; }
    float a[4];
    for (int i = 0; i < 4; i++) a[i] = strtof(argv[i + 1], NULL);
    esp_err_t err = servo_set_all(a[0], a[1], a[2], a[3]);
    printf(err == ESP_OK ? "ok\n" : "setall failed\n");
}

static void cmd_enable(int argc, char **argv) {
    if (argc < 2) { printf("usage: enable <id>\n"); return; }
    esp_err_t err = servo_enable((uint8_t)atoi(argv[1]));
    printf(err == ESP_OK ? "ok\n" : "enable failed\n");
}

static void cmd_disable(int argc, char **argv) {
    if (argc < 2) { printf("usage: disable <id>\n"); return; }
    esp_err_t err = servo_disable((uint8_t)atoi(argv[1]));
    printf(err == ESP_OK ? "ok\n" : "disable failed\n");
}

static void cmd_speed(int argc, char **argv) {
    if (argc < 2) { printf("usage: speed <0..1>\n"); return; }
    esp_err_t err = servo_set_motion_speed(strtof(argv[1], NULL));
    printf(err == ESP_OK ? "ok\n" : "speed failed (must be 0..1)\n");
}

static void cmd_sweep(int argc, char **argv) {
    if (argc < 2) { printf("usage: sweep <id>\n"); return; }
    int id = atoi(argv[1]);
    if (id < 0 || id >= ROBOT_JOINT_COUNT) { printf("bad id (0..3)\n"); return; }

    ServoConfig c;
    if (servo_get_config((uint8_t)id, &c) != ESP_OK) { printf("get config failed\n"); return; }

    printf("sweep servo %d: %.0f .. %.0f deg (demo, wait)\n", id, c.min_angle, c.max_angle);
    for (int r = 0; r < 2; r++) {
        for (float a = c.min_angle; a <= c.max_angle; a += 5.0f) {
            servo_set_angle((uint8_t)id, a);
            vTaskDelay(pdMS_TO_TICKS(30));
        }
        for (float a = c.max_angle; a >= c.min_angle; a -= 5.0f) {
            servo_set_angle((uint8_t)id, a);
            vTaskDelay(pdMS_TO_TICKS(30));
        }
    }
    servo_set_angle((uint8_t)id, c.center_angle);
    printf("sweep done, back to center\n");
}

static void cmd_status(int argc, char **argv) {
    (void)argc; (void)argv;
    for (int i = 0; i < ROBOT_JOINT_COUNT; i++) {
        float cur;
        if (servo_get_current((uint8_t)i, &cur) == ESP_OK) {
            printf("servo %d: commanded=%.1f deg\n", i, cur);
        }
    }
}

typedef struct { const char *name; void (*fn)(int, char **); } Cmd;
static const Cmd s_cmds[] = {
    { "help",    cmd_help },
    { "set",     cmd_set },
    { "setall",  cmd_setall },
    { "enable",  cmd_enable },
    { "disable", cmd_disable },
    { "speed",   cmd_speed },
    { "sweep",   cmd_sweep },
    { "status",  cmd_status },
};

static void dispatch(char *line) {
    char *argv[8];
    int argc = 0;
    char *save = NULL;
    char *tok = strtok_r(line, " \t", &save);
    while (tok != NULL && argc < 8) {
        argv[argc++] = tok;
        tok = strtok_r(NULL, " \t", &save);
    }
    if (argc == 0) return;

    for (size_t i = 0; i < sizeof(s_cmds) / sizeof(s_cmds[0]); i++) {
        if (strcmp(argv[0], s_cmds[i].name) == 0) {
            s_cmds[i].fn(argc, argv);
            return;
        }
    }
    printf("unknown command: %s (try 'help')\n", argv[0]);
}

static void input_task_fn(void *arg) {
    (void)arg;
    char line[LINE_MAX];
    printf("\n=== dog P0 console ===\n");
    print_help();
    for (;;) {
        printf("> ");
        fflush(stdout);
        if (fgets(line, sizeof(line), stdin) == NULL) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }
        line[strcspn(line, "\r\n")] = '\0';
        dispatch(line);
    }
}

esp_err_t serial_console_start(void) {
    BaseType_t r = xTaskCreate(input_task_fn, "input",
                               INPUT_TASK_STACK, NULL, INPUT_TASK_PRIO, NULL);
    return (r == pdPASS) ? ESP_OK : ESP_ERR_NO_MEM;
}
