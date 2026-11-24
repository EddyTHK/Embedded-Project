/** @file mission_task.h
 *
 * @brief Mission Controller task (shared / integration).
 */
#ifndef MISSION_TASK_H
#define MISSION_TASK_H

#include <tk/tkernel.h>

void mission_buttons_init(void);
void mission_task(INT stacd, void * p_exinf);

#endif /* MISSION_TASK_H */

/*** end of file ***/
