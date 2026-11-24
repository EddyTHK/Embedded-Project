/** @file quad.c
 *
 * @brief Quadrature decoder lookup (see quad.h).
 */
#include "quad.h"

/* Index = (prev << 2) | curr.  0 = no move or invalid (see INVALID mask).
 * Forward sequence: 00 -> 01 -> 11 -> 10 -> 00.                          */
static const int8_t g_quad_delta[16] = { 0,  +1, -1, 0,  -1, 0,  0,  +1,
                                         +1, 0,  0,  -1, 0,  -1, +1, 0 };

/* Transitions where both A and B changed: an edge was missed. */
/* Cast: constant fits uint16_t. */
static const uint16_t g_quad_invalid_mask =
    (uint16_t)((1U << 0x3U) | (1U << 0x6U) | (1U << 0x9U) | (1U << 0xCU));

void
quad_init (quad_t * p_q, uint8_t ab_val)
{
    /* Cast: masked to the 2 A/B bits, fits uint8_t. */
    p_q->prev   = (uint8_t)(ab_val & 3U);
    p_q->errors = 0U;
}

int32_t
quad_step (quad_t * p_q, uint8_t ab_val)
{
    /* Cast: widening, uint8_t always fits uint32_t. */
    uint8_t idx = (uint8_t)(((uint32_t)p_q->prev << 2U) | (ab_val & 3U));

    if (((g_quad_invalid_mask >> idx) & 1U) != 0U)
    {
        p_q->errors++;
    }
    /* Cast: masked to the 2 A/B bits, fits uint8_t. */
    p_q->prev = (uint8_t)(ab_val & 3U);

    /* Cast: widening, int8_t always fits int32_t. */
    return ((int32_t)g_quad_delta[idx]);
}

/*** end of file ***/
