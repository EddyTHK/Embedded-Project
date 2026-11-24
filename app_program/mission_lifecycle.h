/** @file mission_lifecycle.h
 * @brief Mission controller lifecycle: queue creation and task start
 * (mission_lifecycle.c).
 */
#ifndef MISSION_LIFECYCLE_H
#define MISSION_LIFECYCLE_H

#include <tk/tkernel.h>

ER app_mission_init(void);
ER app_mission_start(void);

#endif /* MISSION_LIFECYCLE_H */

/*** end of file ***/
