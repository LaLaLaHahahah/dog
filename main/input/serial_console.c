#include "serial_console.h"
#include "servo_controller.h"
#include "storage/robot_config.h"
#include "config.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define LINE_MAX 128
#define INPUT_TASK_STACK 4096
#define INPUT_TASK_PRIO  3

static void ok(void) { printf("OK\n"); }
static void fail(const char *why) { printf("ERR: %s\n", why); }

static void print_help(void) {
    printf(
        "commands (P1):\n"
        "  servo <id> <angle>         0-3, deg (MANUAL)\n"
        "  servo all <angle>          all four same angle\n"
        "  offset <id> <deg>          set zero offset\n"
        "  direction <id> <-1|1>      set direction\n"
        "  limit <id> <min> <max>     set angle limits\n"
        "  calib enter <id>           enter calib (release limits, slow)\n"
        "  calib step <id> <deg>      step (default 1 deg)\n"
        "  calib exit                 back to safe pose\n"
        "  save | load | reset        config storage\n"
        "  status | config            query state/config\n"
        "  enable <id> | disable <id> (aux)\n"
        "  sweep <id>                 (aux demo)\n"
        "  speed <0..1>               (aux, motion_speed)\n");
}

static void cmd_help(int argc, char **argv) {
    (void)argc; (void)argv;
    print_help();
}

static void cmd_servo(int argc, char **argv) {
    if (argc < 2) { fail("usage: servo <id> <angle> | servo all <angle>"); return; }

    if (strcmp(argv[1], "all") == 0) {
        if (argc < 3) { fail("usage: servo all <angle>"); return; }
        float a = strtof(argv[2], NULL);
        bool calib; uint8_t cid;
        servo_calib_state(&calib, &cid);
        if (calib) { fail("calib active"); return; }
        esp_err_t e = servo_set_all(a, a, a, a);
        e == ESP_OK ? ok() : fail("set all failed");
        return;
    }

    if (argc < 3) { fail("usage: servo <id> <angle>"); return; }
    int id = atoi(argv[1]);
    float a = strtof(argv[2], NULL);
    if (id < 0 || id >= ROBOT_JOINT_COUNT) { fail("id out of range"); return; }

    bool calib; uint8_t cid;
    servo_calib_state(&calib, &cid);
    if (calib && (uint8_t)id != cid) { fail("calib active on other servo"); return; }

    esp_err_t e = servo_set_angle((uint8_t)id, a);
    e == ESP_OK ? ok() : fail("set failed");
}

static void cmd_offset(int argc, char **argv) {
    if (argc < 3) { fail("usage: offset <id> <deg>"); return; }
    int id = atoi(argv[1]);
    if (id < 0 || id >= ROBOT_JOINT_COUNT) { fail("id out of range"); return; }
    ServoConfig c;
    if (servo_get_config((uint8_t)id, &c) != ESP_OK) { fail("get config failed"); return; }
    c.offset = strtof(argv[2], NULL);
    servo_set_config((uint8_t)id, &c) == ESP_OK ? ok() : fail("invalid offset");
}

static void cmd_direction(int argc, char **argv) {
    if (argc < 3) { fail("usage: direction <id> <-1|1>"); return; }
    int id = atoi(argv[1]);
    int d = atoi(argv[2]);
    if (id < 0 || id >= ROBOT_JOINT_COUNT) { fail("id out of range"); return; }
    if (d != 1 && d != -1) { fail("direction must be -1 or 1"); return; }
    ServoConfig c;
    if (servo_get_config((uint8_t)id, &c) != ESP_OK) { fail("get config failed"); return; }
    c.direction = (int8_t)d;
    servo_set_config((uint8_t)id, &c) == ESP_OK ? ok() : fail("invalid direction");
}

static void cmd_limit(int argc, char **argv) {
    if (argc < 4) { fail("usage: limit <id> <min> <max>"); return; }
    int id = atoi(argv[1]);
    if (id < 0 || id >= ROBOT_JOINT_COUNT) { fail("id out of range"); return; }
    ServoConfig c;
    if (servo_get_config((uint8_t)id, &c) != ESP_OK) { fail("get config failed"); return; }
    c.min_angle = strtof(argv[2], NULL);
    c.max_angle = strtof(argv[3], NULL);
    servo_set_config((uint8_t)id, &c) == ESP_OK ? ok() : fail("invalid limits");
}

static void cmd_calib(int argc, char **argv) {
    if (argc < 2) { fail("usage: calib enter <id> | step <id> <deg> | exit"); return; }

    if (strcmp(argv[1], "enter") == 0) {
        if (argc < 3) { fail("usage: calib enter <id>"); return; }
        int id = atoi(argv[2]);
        if (id < 0 || id >= ROBOT_JOINT_COUNT) { fail("id out of range"); return; }
        servo_calib_enter((uint8_t)id) == ESP_OK ? ok() : fail("calib enter failed");
    } else if (strcmp(argv[1], "step") == 0) {
        if (argc < 4) { fail("usage: calib step <id> <deg>"); return; }
        int id = atoi(argv[2]);
        if (id < 0 || id >= ROBOT_JOINT_COUNT) { fail("id out of range"); return; }
        esp_err_t e = servo_calib_step((uint8_t)id, strtof(argv[3], NULL));
        e == ESP_OK ? ok() : fail("invalid state (not in calib on this servo)");
    } else if (strcmp(argv[1], "exit") == 0) {
        servo_calib_exit() == ESP_OK ? ok() : fail("calib exit failed");
    } else {
        fail("usage: calib enter <id> | step <id> <deg> | exit");
    }
}

static void cmd_save(int argc, char **argv) {
    (void)argc; (void)argv;
    robot_config_save() == ESP_OK ? ok() : fail("save failed");
}

static void cmd_load(int argc, char **argv) {
    (void)argc; (void)argv;
    robot_config_load() == ESP_OK ? ok() : fail("load failed (keeping current)");
}

static void cmd_reset(int argc, char **argv) {
    (void)argc; (void)argv;
    robot_config_reset() == ESP_OK ? ok() : fail("reset failed");
}

static void cmd_status(int argc, char **argv) {
    (void)argc; (void)argv;
    bool calib; uint8_t cid;
    servo_calib_state(&calib, &cid);
    printf("calib: %s\n", calib ? "active" : "inactive");
    if (calib) printf("  on servo %d\n", cid);
    for (int i = 0; i < ROBOT_JOINT_COUNT; i++) {
        float cur;
        if (servo_get_current((uint8_t)i, &cur) == ESP_OK) {
            printf("servo %d: commanded=%.1f deg\n", i, cur);
        }
    }
}

static void cmd_config(int argc, char **argv) {
    (void)argc; (void)argv;
    ServoConfig cfgs[ROBOT_JOINT_COUNT];
    servo_get_all_config(cfgs);
    for (int i = 0; i < ROBOT_JOINT_COUNT; i++) {
        ServoConfig *c = &cfgs[i];
        printf("servo %d: ch=%u center=%.1f offset=%.1f dir=%d "
               "min=%.1f max=%.1f speed=%.1f pulse=%u..%u\n",
               i, c->channel, (double)c->center_angle, (double)c->offset, c->direction,
               (double)c->min_angle, (double)c->max_angle, (double)c->max_speed,
               c->min_pulse_us, c->max_pulse_us);
    }
    float sp;
    servo_get_motion_speed(&sp);
    printf("motion_speed=%.2f\n", (double)sp);
}

static void cmd_enable(int argc, char **argv) {
    if (argc < 2) { fail("usage: enable <id>"); return; }
    int id = atoi(argv[1]);
    if (id < 0 || id >= ROBOT_JOINT_COUNT) { fail("id out of range"); return; }
    servo_enable((uint8_t)id) == ESP_OK ? ok() : fail("enable failed");
}

static void cmd_disable(int argc, char **argv) {
    if (argc < 2) { fail("usage: disable <id>"); return; }
    int id = atoi(argv[1]);
    if (id < 0 || id >= ROBOT_JOINT_COUNT) { fail("id out of range"); return; }
    servo_disable((uint8_t)id) == ESP_OK ? ok() : fail("disable failed");
}

static void cmd_speed(int argc, char **argv) {
    if (argc < 2) { fail("usage: speed <0..1>"); return; }
    servo_set_motion_speed(strtof(argv[1], NULL)) == ESP_OK ? ok() : fail("speed must be 0..1");
}

static void cmd_sweep(int argc, char **argv) {
    if (argc < 2) { fail("usage: sweep <id>"); return; }
    int id = atoi(argv[1]);
    if (id < 0 || id >= ROBOT_JOINT_COUNT) { fail("id out of range"); return; }

    ServoConfig c;
    if (servo_get_config((uint8_t)id, &c) != ESP_OK) { fail("get config failed"); return; }

    printf("sweep servo %d: %.0f .. %.0f deg (demo)\n", id, (double)c.min_angle, (double)c.max_angle);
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

typedef struct { const char *name; void (*fn)(int, char **); } Cmd;
static const Cmd s_cmds[] = {
    { "help",      cmd_help },
    { "servo",     cmd_servo },
    { "offset",    cmd_offset },
    { "direction", cmd_direction },
    { "limit",     cmd_limit },
    { "calib",     cmd_calib },
    { "save",      cmd_save },
    { "load",      cmd_load },
    { "reset",     cmd_reset },
    { "status",    cmd_status },
    { "config",    cmd_config },
    { "enable",    cmd_enable },
    { "disable",   cmd_disable },
    { "speed",     cmd_speed },
    { "sweep",     cmd_sweep },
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
    fail("unknown command");
}

static void input_task_fn(void *arg) {
    (void)arg;
    char line[LINE_MAX];
    printf("\n=== dog P1 console ===\n");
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
