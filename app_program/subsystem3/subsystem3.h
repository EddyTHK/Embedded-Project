/** @file subsystem3.h
 * @brief Buddy 3 public lifecycle interface; see TEAM.md for transport
 * ownership.
 */
#ifndef SUBSYSTEM3_H
#define SUBSYSTEM3_H
#include "../app.h"
#include "line_task.h"
ER subsystem3_init(void);
ER subsystem3_start(void);
#include "subsystem3_test.h"
#endif
