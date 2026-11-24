/** @file app_runtime.h
 * @brief Startup gate and checked task / message-buffer creation
 * (app_runtime.c).
 */
#ifndef APP_RUNTIME_H
#define APP_RUNTIME_H

#include <stdbool.h>
#include <stdint.h>
#include <tk/tkernel.h>

/** Create and start a task.  prc = TP_PRC1 (core 0), TP_PRC2 (core 1), or 0
 *  for "any core". */
IMPORT ID app_start_task(FP p_entry, PRI pri, UW prc, const char * p_name);
ER        app_create_queue(ID * p_id, uint32_t depth);
void      app_wait_ready(void);
void      app_release_tasks(void);
bool      app_is_ready(void);

#endif /* APP_RUNTIME_H */

/*** end of file ***/
