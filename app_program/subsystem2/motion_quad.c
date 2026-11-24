/** @file motion_quad.c
 *
 * @brief Table-driven x4 quadrature decoding (see motion_quad.h).
 *
 * Called from the encoder ISR, so it is short, branch-light and has no
 * division.  Only the ISR writes count/errors; the motion task reads count
 * as one aligned 32-bit load, which is atomic on the Cortex-M0+.
 */
#include "motion_quad.h"

#define QUAD_AB_MASK (0x03U)
#define QUAD_ERR_MAX (0xFFFFU)
#define QUAD_ILLEGAL (2) /* table marker, never added to count */

/* Index = (prev << 2) | now, Gray sequence 00 -> 01 -> 11 -> 10 = +1.      */
static const int8_t g_quad_table[16] = {
    /* now: 00  01  10  11                      prev */
    0,
    +1,
    -1,
    QUAD_ILLEGAL, /* 00 */
    -1,
    0,
    QUAD_ILLEGAL,
    +1, /* 01 */
    +1,
    QUAD_ILLEGAL,
    0,
    -1, /* 10 */
    QUAD_ILLEGAL,
    -1,
    +1,
    0 /* 11 */
};

void
motion_quad_init (motion_quad_t * p_q, uint8_t ab_now, int8_t sign)
{
    p_q->count  = 0;
    p_q->errors = 0U;
    /* Cast: masked to the 2 A/B bits, fits uint8_t. */
    p_q->state = (uint8_t)(ab_now & QUAD_AB_MASK);
    /* Cast: constant fits int8_t. */
    p_q->sign = (sign < 0) ? (int8_t)-1 : (int8_t)1;
}

void
motion_quad_update (motion_quad_t * p_q, uint8_t ab_now)
{
    /* Cast: masked to the 2 A/B bits, fits uint8_t. */
    uint8_t now = (uint8_t)(ab_now & QUAD_AB_MASK);
    /* Cast: (state << 2) | now is 0..15, fits uint8_t and indexes the 16-entry
     * table. */
    int8_t step = g_quad_table[(uint8_t)((p_q->state << 2U) | now)];

    if (QUAD_ILLEGAL == step)
    {
        if (p_q->errors < QUAD_ERR_MAX)
        {
            p_q->errors++;
        }
    }
    else
    {
        /* Cast: widening, int always fits int32_t. */
        p_q->count += (int32_t)(step * p_q->sign);
    }

    p_q->state = now;
}

/*** end of file ***/
