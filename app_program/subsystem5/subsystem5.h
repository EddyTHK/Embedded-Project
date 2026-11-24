/** @file subsystem5.h
 * @brief Buddy 5 public lifecycle interface; see TEAM.md for transport
 * ownership.
 */
#ifndef SUBSYSTEM5_H
#define SUBSYSTEM5_H
#include "../app.h"
#include "obstacle_task.h"
ER subsystem5_init(void);
ER subsystem5_start(void);
#include "subsystem5_test.h"
#endif
