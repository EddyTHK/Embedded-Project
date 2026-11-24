/** @file motion_quad.h
 *
 * @brief Table-driven x4 quadrature decoding (portable, host-testable).
 *
 * Each encoder edge interrupt passes the new 2-bit A/B state.  The 16-entry
 * table maps (previous << 2 | current) to -1, 0 or +1.  Both bits changing
 * at once is physically impossible for a healthy quadrature signal, so it is
 * counted as an error (missed edge or noise) instead of being guessed; the
 * motion controller raises FAULT_ENCODER_x when errors accumulate.
 */
#ifndef MOTION_QUAD_H
#define MOTION_QUAD_H

#include <stdint.h>

typedef struct
{
    volatile int32_t  count;    /* signed x4 count, + = forward            */
    volatile uint16_t errors;   /* illegal transitions (saturating)        */
    uint8_t           state;    /* last A/B state, bit1 = A, bit0 = B      */
    int8_t            sign;     /* +1 or -1: flips direction per wheel     */
} motion_quad_t;

void motion_quad_init(motion_quad_t * p_q, uint8_t ab_now, int8_t sign);
void motion_quad_update(motion_quad_t * p_q, uint8_t ab_now);

#endif /* MOTION_QUAD_H */

/*** end of file ***/