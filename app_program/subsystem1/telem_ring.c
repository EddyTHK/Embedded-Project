/** @file telem_ring.c
 *
 * @brief Overwrite-oldest frame ring (see telem_ring.h).
 */
#include <tk/tkernel.h>
#include "telem_ring.h"

static telem_frame_t g_slots[TELEM_RING_SLOTS];
static uint32_t      g_head        = 0U; /* next write */
static uint32_t      g_tail        = 0U; /* next read  */
static uint32_t      g_overwritten = 0U;
static uint32_t      g_send_fails  = 0U;

void
telem_ring_push (telem_topic_t topic, uint8_t const * p_data, uint8_t len)
{
    UINT     intsts;
    uint32_t idx;
    uint32_t slot;

    /* Cast: constant fits uint8_t. */
    len = (len > TELEM_RING_MAX_BYTES) ? (uint8_t)TELEM_RING_MAX_BYTES : len;

    /* The higher-priority radio task may pop at any time, so the copy is
     * done inside the critical section (<= 24 bytes, ~50 cycles).        */
    DI(intsts);
    slot = g_head % TELEM_RING_SLOTS;
    if ((g_head - g_tail) >= TELEM_RING_SLOTS)
    {
        g_tail++; /* drop the oldest frame */
        g_overwritten++;
    }
    /* Casts: telem_topic_t has two values (1 bit); len was clamped to
     * TELEM_RING_MAX_BYTES (< 32, 5 bits) above. */
    g_slots[slot].topic = (uint8_t)((uint32_t)topic & 0x1U);
    /* Cast: masked to 5 bits, fits uint8_t. */
    g_slots[slot].len = (uint8_t)(len & 0x1FU);
    for (idx = 0U; idx < len; idx++)
    {
        g_slots[slot].data[idx] = p_data[idx];
    }
    g_head++;
    EI(intsts);
}

bool
telem_ring_pop (telem_frame_t * p_out)
{
    UINT intsts;
    bool b_ok = false;

    DI(intsts);
    if (g_tail != g_head)
    {
        *p_out = g_slots[g_tail % TELEM_RING_SLOTS];
        g_tail++;
        b_ok = true;
    }
    EI(intsts);
    return (b_ok);
}

bool
telem_ring_peek (telem_frame_t * p_out, uint32_t * p_ticket)
{
    UINT intsts;
    bool b_ok = false;

    DI(intsts);
    if (g_tail != g_head)
    {
        *p_out    = g_slots[g_tail % TELEM_RING_SLOTS];
        *p_ticket = g_tail;
        b_ok      = true;
    }
    EI(intsts);
    return (b_ok);
}

void
telem_ring_drop_front (uint32_t ticket)
{
    UINT intsts;

    DI(intsts);
    if ((g_tail == ticket) && (g_tail != g_head)) /* not already overwritten */
    {
        g_tail++;
    }
    EI(intsts);
}

void
telem_ring_note_send_fail (void)
{
    g_send_fails++;
}

uint32_t
telem_ring_send_fails (void)
{
    return (g_send_fails);
}

uint32_t
telem_ring_overwritten (void)
{
    return (g_overwritten);
}

/*** end of file ***/
