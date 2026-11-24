/** @file motion_task.h
 *
 * @brief Buddy 2 Motion Control task: the ONLY code that drives the motors.
 */
#ifndef MOTION_TASK_H
#define MOTION_TASK_H

#include <stdint.h>
#include <stdbool.h>
#include <tk/tkernel.h>
#include "drv_motion.h"

bool motion_init(void); /* PWM + encoder IRQs; call once   */
void motion_task(INT stacd, void * p_exinf);

/* Bench helpers used by the boot-time test modes (app_bench.c). */
/* Hardware helpers are declared in drv_motion.h. */

#endif /* MOTION_TASK_H */

/*** end of file ***/
