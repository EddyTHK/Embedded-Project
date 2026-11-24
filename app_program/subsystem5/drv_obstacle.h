/** @file drv_obstacle.h
 * @brief Buddy 5 ultrasonic/servo hardware. Runtime calls belong to its owner
 * task.
 */
#ifndef DRV_OBSTACLE_H
#define DRV_OBSTACLE_H
#include <stdint.h>
#include <stdbool.h>
bool     drv_obstacle_init(void);
uint16_t obstacle_ping_cm(void);
void     drv_obstacle_servo_to(uint32_t degrees);
void     drv_obstacle_servo_hold(
    uint32_t degrees); /* 2026-11-18: like _to, but keeps driving the servo */
uint16_t drv_obstacle_ping_median(void);
void
drv_obstacle_servo_set(uint32_t degrees); /* v20.30: no ramp, pulses stay on */
void     drv_obstacle_servo_hold_off(void); /* v20.30: release pulses */
uint32_t drv_obstacle_servo_deg(void);      /* v20.90: last commanded angle */
#endif
