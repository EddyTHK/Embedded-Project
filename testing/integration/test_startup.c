/** @file test_startup.c
 * @brief Fault injection into real startup/lifecycle code, with kernel/HAL doubles.
 * Each invocation is a new process so actual static initialization is tested.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <setjmp.h>
#include "app.h"

extern INT usermain(void);
static jmp_buf g_end;
static char const * g_case;
static int g_fail_n;
static int g_queues;
static int g_tasks;
static int g_started;
static int g_deleted;
static int g_hw;
static int g_test_calls;
static int g_violation;
static app_mode_t g_mode;

static int fail(char const * kind, int index)
{
    return ((strcmp(g_case, kind) == 0) && (g_fail_n == index));
}

ID tk_cre_mbf(T_CMBF const * p_cfg)
{
    g_queues++;
    if ((p_cfg->maxmsz != 4) || (p_cfg->bufsz <= 0)) { g_violation++; }
    return fail("queue", g_queues) ? E_NOMEM : g_queues;
}

ID tk_cre_tsk(T_CTSK const * p_cfg)
{
    g_tasks++;
    if ((g_queues != 3) || app_is_ready() || (p_cfg->task == NULL)) { g_violation++; }
    return fail("create", g_tasks) ? E_NOMEM : 10 + g_tasks;
}

ER tk_sta_tsk(ID id, INT code)
{
    (void)id; (void)code;
    g_started++;
    if (app_is_ready()) { g_violation++; }
    return fail("start", g_started) ? E_SYS : E_OK;
}

ER tk_del_tsk(ID id) { (void)id; g_deleted++; return E_OK; }
ER tk_snd_mbf(ID id, void const * p_message, INT size, TMO timeout)
{ (void)id; (void)p_message; (void)size; (void)timeout; return E_OK; }
ER tk_dly_tsk(TMO delay) { (void)delay; return E_OK; }
ER tk_slp_tsk(TMO timeout) { (void)timeout; longjmp(g_end, 1); return E_OK; }
INT tm_printf(UB const * p_format, ...) { (void)p_format; return 0; }

bool hal_init(void) { g_hw++; return !fail("hardware", 1); }
bool motion_init(void) { g_hw++; return !fail("hardware", 2); }
bool line_init(void) { g_hw++; return !fail("hardware", 3); }
bool imu_init(void) { g_hw++; return !fail("hardware", 4); }
bool obstacle_init(void) { g_hw++; return !fail("hardware", 5); }
void motion_raw_drive(int32_t left, int32_t right)
{ if ((left != 0) || (right != 0)) { g_violation++; } }
void mission_buttons_init(void) {}
void app_bench_select(void) { g_app_mode = g_mode; }
void app_bench_run(void) {}

#define TASK_DOUBLE(name) void name(INT code, void * context) \
{ (void)code; (void)context; g_violation++; }
TASK_DOUBLE(motion_task)
TASK_DOUBLE(line_task)
TASK_DOUBLE(barcode_sampler_task)   /* S3 second task (2 kHz barcode clock) */
TASK_DOUBLE(imu_task)
TASK_DOUBLE(obstacle_task)
TASK_DOUBLE(telemetry_task)
TASK_DOUBLE(mission_task)

#define TEST_DOUBLE(n) void subsystem##n##_test(void) { g_test_calls++; }
TEST_DOUBLE(1)
TEST_DOUBLE(2)
TEST_DOUBLE(3)
TEST_DOUBLE(4)
TEST_DOUBLE(5)

int main(int argc, char ** argv)
{
    int expected_success;
    int expected_tasks;
    if (argc != 4) { return 2; }
    g_case = argv[1];
    g_fail_n = atoi(argv[2]);
    g_mode = (app_mode_t)atoi(argv[3]);
    expected_success = ((strcmp(g_case, "normal") == 0) || fail("hardware", 4));
    expected_tasks = (g_mode == APP_MODE_NORMAL) ? 7 : ((g_mode == APP_MODE_STRAIGHT) ? 1 : 0);
    if (setjmp(g_end) == 0) { (void)usermain(); }
#if APP_TEST
    (void)expected_success;
    (void)expected_tasks;
    if (g_hw || g_tasks || g_started || app_is_ready() || (g_test_calls != 5)) { g_violation++; }
#else
    if (app_is_ready() != (expected_success != 0)) { g_violation++; }
    if (expected_success && ((g_queues != 3) || (g_started != expected_tasks))) { g_violation++; }
    if (!expected_success && (strcmp(g_case, "create") != 0) &&
        (strcmp(g_case, "start") != 0) && g_tasks) { g_violation++; }
    if ((strcmp(g_case, "start") == 0) && (g_deleted != 1)) { g_violation++; }
#endif
    printf("startup %s/%d mode=%d: %s (queues=%d created=%d started=%d ready=%d)\n",
           g_case, g_fail_n, (int)g_mode, g_violation ? "FAIL" : "PASS",
           g_queues, g_tasks, g_started, app_is_ready());
    return g_violation ? 1 : 0;
}
