/** @file telem_ring.h
 *
 * @brief Fixed-size frame ring: telemetry task (producer) -> radio task
 *        (consumer).  Approved design: a bounded ring that OVERWRITES the
 *        oldest frame during long outages, never dynamic allocation.
 *        Index updates run with interrupts masked (a few instructions), so
 *        overwrite-oldest is race-free on the single-core build.
 */
#ifndef TELEM_RING_H
#define TELEM_RING_H

#include <stdint.h>
#include <stdbool.h>

/* 2026-11-18: 8 -> 32 slots (3.2 s of telemetry): frames now wait here
 * through a Wi-Fi stall instead of being overwritten after 0.8 s.      */
#define TELEM_RING_SLOTS     (32U)
#define TELEM_RING_MAX_BYTES (24U)

typedef enum
{
    TOPIC_TELEMETRY = 0,
    TOPIC_STATUS    = 1
} telem_topic_t;

/* One queued MQTT frame (CR1: topic 1 bit + length 5 bits in one byte). */
typedef struct
{
    uint8_t topic : 1; /* telem_topic_t                    */
    uint8_t len   : 5; /* 0..TELEM_RING_MAX_BYTES bytes     */
    uint8_t data[TELEM_RING_MAX_BYTES];
} telem_frame_t;

_Static_assert(TELEM_RING_MAX_BYTES < 32U, "frame length fits 5 bits");
_Static_assert(sizeof(telem_frame_t) == (TELEM_RING_MAX_BYTES + 1U),
               "one header byte per frame");

void telem_ring_push(telem_topic_t topic, uint8_t const * p_data, uint8_t len);
bool telem_ring_pop(telem_frame_t * p_out);
/* 2026-11-18: look at the oldest frame without removing it; remove it only
 * once it was really handed to MQTT (telem_ring_drop_front with the same
 * ticket).  A frame MQTT could not take stays queued for the next poll. */
bool     telem_ring_peek(telem_frame_t * p_out, uint32_t * p_ticket);
void     telem_ring_drop_front(uint32_t ticket);
uint32_t telem_ring_overwritten(void);
void     telem_ring_note_send_fail(void);
uint32_t telem_ring_send_fails(void);

#endif /* TELEM_RING_H */

/*** end of file ***/
