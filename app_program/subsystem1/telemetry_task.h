/** @file telemetry_task.h
 *
 * @brief Buddy 1 telemetry task (lowest car priority).
 *
 * Every 100 ms (FR16) builds the 21-byte binary telemetry frame (CR1) from
 * the shared status words and queues it for MQTT; every 1 s (FR20) a 9-byte
 * heartbeat.  It also prints a one-line human-readable status to the USB
 * console every second, so the car can be tested without Wi-Fi.
 */
#ifndef TELEMETRY_TASK_H
#define TELEMETRY_TASK_H

#include <tk/tkernel.h>

void telemetry_task(INT stacd, void * p_exinf);

#endif /* TELEMETRY_TASK_H */

/*** end of file ***/
