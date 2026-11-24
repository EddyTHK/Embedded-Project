/** @file app.h
 * @brief Definitions shared by the whole team.  Changed only by team
 *      agreement.
 *
 *      Anything that belongs to ONE subsystem goes in that subsystem's own
 *      header instead (app_program/subsystemN/subsystemN.h).
 */

#ifndef APP_H
#define APP_H

#include <tk/tkernel.h>  /* micro T-Kernel API (tk_xxx_yyy) */
#include <tm/tmonitor.h> /* T-Monitor API: tm_printf() console output */
#include <bsp/libbsp.h>  /* Board helpers: gpio_set_pin/val, pwm_... */

/* ---------------------------------------------------------------------
 *  Pins: free for projects are GP0..GP22 and GP26..GP28.  GP0/GP1 are
 *  taken by UART0 when built with "make CRASH_REPORT=1" (see README).
 *  Never use GP23/24/25/29: they are wired to the Pico W radio.
 *  Claim every pin in TEAM.md section 2 before using it.
 * --------------------------------------------------------------------- */

/* ---------------------------------------------------------------------
 *  Task priorities: 1 is the highest; the kernel's USB console (3) and
 *  WiFi service runs at the documented application-selected priority. Each
 * subsystem has its own band (TEAM.md section 4), defined in its own header.
 * --------------------------------------------------------------------- */
#define TASK_STACK_SIZE 3072 /* bytes; tm_printf needs ~1 KB */

/* Task and message-buffer creation, startup gate: app_runtime.c. */
#include "app_runtime.h"

/* ---------------------------------------------------------------------
 *  Every subsystem provides these.  usermain() calls ALL the _init()
 *  functions first and only then ALL the _start() functions, so every
 *  kernel object exists before any task can use it.
 *    subsystemN_init()   create this subsystem's kernel objects
 *    subsystemN_start()  create and start this subsystem's tasks
 *    subsystemN_test()   on-target tests, only in test builds (make TEST=1)
 * --------------------------------------------------------------------- */
IMPORT ER subsystem1_init(void);
IMPORT ER subsystem2_init(void);
IMPORT ER subsystem3_init(void);
IMPORT ER subsystem4_init(void);
IMPORT ER subsystem5_init(void);

IMPORT ER subsystem1_start(void);
IMPORT ER subsystem2_start(void);
IMPORT ER subsystem3_start(void);
IMPORT ER subsystem4_start(void);
IMPORT ER subsystem5_start(void);

#include "subsystem1/subsystem1_test.h"
#include "subsystem2/subsystem2_test.h"
#include "subsystem3/subsystem3_test.h"
#include "subsystem4/subsystem4_test.h"
#include "subsystem5/subsystem5_test.h"

#include <stdbool.h>
#include <stdint.h>
#include "car_config.h"
#include "car_ipc.h"

typedef enum
{
    APP_MODE_NORMAL = 0,
    APP_MODE_SENSOR,
    APP_MODE_MOTOR,
    APP_MODE_STRAIGHT
} app_mode_t;

extern app_mode_t g_app_mode;

#include "app_bench.h"
#include "mission_lifecycle.h"

#endif /* APP_H */

/*** end of file ***/
