/** @file subsystem4.h
 * @brief Buddy 4 public lifecycle interface; see TEAM.md for transport
 * ownership.
 */
#ifndef SUBSYSTEM4_H
#define SUBSYSTEM4_H
#include "../app.h"
#include "imu_task.h"
ER subsystem4_init(void);
ER subsystem4_start(void);
#include "subsystem4_test.h"
#endif
