/** @file car_net.h
 *
 * @brief Bridge between the MQTT client (car_net.c, compiled against lwIP
 *        and Pico SDK headers) and the kernel side (telemetry_task.c).
 *        Plain C types only: the kernel headers and the SDK/lwIP headers
 *        define conflicting macros and types (size_t, *_BASE), so the two
 *        worlds never include each other.
 */
#ifndef CAR_NET_H
#define CAR_NET_H

#include <stdint.h>

uint32_t car_net_bridge_ready(void);
void     car_net_poll(uint32_t link_up); /* radio task */

/* Implemented on the kernel side (telemetry_task.c). */
void     car_net_bridge_state(uint32_t comms_state, uint32_t loss_fault_bits);
void     car_net_bridge_command(uint32_t cmd, uint32_t seq);
uint32_t car_net_bridge_set_barcode_map(uint8_t const letters[4]);
uint32_t car_net_bridge_get_barcode_map(void);
void     car_net_bridge_log(const char * p_msg);

#endif /* CAR_NET_H */

/*** end of file ***/
