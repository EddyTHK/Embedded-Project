/** @file app_main.c
 * @brief Professor-template entry: initialize all owners, then start tasks.
 */
#include "app_main.h"
#include "app.h"
#include "car_config.h"
#include "drv_gpio.h"
#include "mission_task.h"
#include "subsystem2/subsystem2.h"

static void
app_halt (const char * p_phase, ER error)
{
#if !APP_TEST
    subsystem2_stop();
#endif
    /* Casts: string literal passed as the T-Monitor UB pointer type; widening,
     * ER always fits int. */
    tm_printf((UB *)"[init] %s failed: %d; task gate remains closed\n", p_phase,
              (int)error);
    for (;;)
    {
        /* Cast: result deliberately unused. */
        (void)tk_slp_tsk(TMO_FEVR);
    }
}

EXPORT INT
usermain (void)
{
    ER result;

    /* Cast: string literal passed as the T-Monitor UB pointer type. */
    tm_printf((UB *)"\n=== CSC12 / professor project template / SMP=0 ===\n");
#if !APP_TEST
    if (!hal_init())
    {
        app_halt("GPIO dispatcher", E_SYS);
    }
    mission_buttons_init();
    app_bench_select();
#endif
    /* Phase 1: every owner creates objects before any application task starts.
     */
    result = subsystem1_init();
    if (result < E_OK)
    {
        app_halt("subsystem1_init", result);
    }
    result = subsystem2_init();
    if (result < E_OK)
    {
        app_halt("subsystem2_init", result);
    }
    result = subsystem3_init();
    if (result < E_OK)
    {
        app_halt("subsystem3_init", result);
    }
    result = subsystem4_init();
    if (result < E_OK)
    {
        app_halt("subsystem4_init", result);
    }
    result = subsystem5_init();
    if (result < E_OK)
    {
        app_halt("subsystem5_init", result);
    }
    result = app_mission_init();
    if (result < E_OK)
    {
        app_halt("app_mission_init", result);
    }

    /* Phase 2: task entry wrappers wait until every start has succeeded. */
    result = subsystem1_start();
    if (result < E_OK)
    {
        app_halt("subsystem1_start", result);
    }
    result = subsystem2_start();
    if (result < E_OK)
    {
        app_halt("subsystem2_start", result);
    }
    result = subsystem3_start();
    if (result < E_OK)
    {
        app_halt("subsystem3_start", result);
    }
    result = subsystem4_start();
    if (result < E_OK)
    {
        app_halt("subsystem4_start", result);
    }
    result = subsystem5_start();
    if (result < E_OK)
    {
        app_halt("subsystem5_start", result);
    }
    result = app_mission_start();
    if (result < E_OK)
    {
        app_halt("app_mission_start", result);
    }

#if APP_TEST
    /* Pure checks only: no sensor, PWM or autonomous task is started. */
    subsystem1_test();
    subsystem2_test();
    subsystem3_test();
    subsystem4_test();
    subsystem5_test();
#else
    app_release_tasks();
    app_bench_run();
    /* Cast: string literal passed as the T-Monitor UB pointer type. */
    tm_printf((UB *)"[car] all tasks started; GP20 start/pause, GP21 E-stop\n");
    /* Build tag: confirms which firmware is on the car when reading a log. */
    /* Cast: string literal passed as the T-Monitor UB pointer type. */
    tm_printf(
        (UB *)"[car] build csc12-v21.08 (bypass pass length from the side "
              "readings - no fixed extra runs; scan 80 deg/s; servo trim +25, "
              "left travel 70): cruise=%d barcode-scan=%d ff=%d/%d ki=%d "
              "junction-stop=on axle=%dmm\n",
        CAR_CRUISE_MM_S, CAR_BARCODE_SCAN_MM_S, CAR_FF_Q8, CAR_FF_OFFSET,
        CAR_KI_Q8, CAR_JUNCTION_TO_AXLE_MM);
#endif
    for (;;)
    {
        /* Cast: result deliberately unused. */
        (void)tk_slp_tsk(TMO_FEVR);
    }
    return (0);
}

/*** end of file ***/
