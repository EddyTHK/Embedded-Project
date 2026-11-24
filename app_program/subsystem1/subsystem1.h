/** @file subsystem1.h
 * @brief Buddy 1 public lifecycle interface; see TEAM.md for transport
 * ownership.
 */
#ifndef SUBSYSTEM1_H
#define SUBSYSTEM1_H
#include "../app.h"
#include "telemetry_task.h"
ER subsystem1_init(void);
ER subsystem1_start(void);
#include "subsystem1_test.h"
#endif
