/** @file drv_motion.h
 * @brief Motor and quadrature hardware interface; only Buddy 2 may drive
 * motors.
 */
#ifndef DRV_MOTION_H
#define DRV_MOTION_H
#include <stdint.h>
#include <stdbool.h>
bool drv_motion_init(void);
void motion_raw_drive(int32_t duty_l, int32_t duty_r);
void motion_encoder_errors(uint32_t * p_left, uint32_t * p_right);
#endif
