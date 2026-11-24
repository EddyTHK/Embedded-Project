/** @file subsystem2.h
 * @brief Buddy 2 public lifecycle interface; see TEAM.md for transport
 * ownership.
 */
#ifndef SUBSYSTEM2_H
#define SUBSYSTEM2_H
#include "../app.h"
#include "motion_task.h"
ER   subsystem2_init(void);
ER   subsystem2_start(void);
void subsystem2_stop(void);
#include "motion_bench.h"
#include "subsystem2_test.h"
#endif
