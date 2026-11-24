/** @file drv_obstacle.h
 * @brief Buddy 5 ultrasonic/servo hardware. Runtime calls belong to its owner task.
 */
#ifndef DRV_OBSTACLE_H
#define DRV_OBSTACLE_H
#include <stdint.h>
#include <stdbool.h>
bool drv_obstacle_init(void);
uint16_t obstacle_ping_cm(void);
void drv_obstacle_servo_to(uint32_t degrees);
uint16_t drv_obstacle_ping_median(void);
#endif