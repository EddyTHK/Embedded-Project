/** @file imu_task.h
 *
 * @brief Buddy 4 IMU / Terrain task.  Reports events; never drives motors.
 */
#ifndef IMU_TASK_H
#define IMU_TASK_H

#include <stdbool.h>
#include <tk/tkernel.h>

bool imu_init(void);
void imu_task(INT stacd, void * p_exinf);

#endif /* IMU_TASK_H */

/*** end of file ***/
