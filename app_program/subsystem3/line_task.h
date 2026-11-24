/** @file line_task.h
 *
 * @brief Buddy 3 Line & Barcode task.  Never drives the motors: it publishes
 *        a steering correction (g_steer_word) and posts navigation events.
 */
#ifndef LINE_TASK_H
#define LINE_TASK_H

#include <stdbool.h>
#include <tk/tkernel.h>
#include "car_types.h"

bool      line_init(void);
void      line_task(INT stacd, void * p_exinf);
void      barcode_sampler_task(INT stacd, void * p_exinf);
nav_cmd_t line_symbol_to_cmd(char symbol);

#endif /* LINE_TASK_H */

/*** end of file ***/
