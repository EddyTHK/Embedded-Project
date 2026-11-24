/** @file quad.h
 *
 * @brief Quadrature decoder (pure logic, interrupt-safe, host-testable).
 *
 * Called on every A or B edge with the current A/B levels.  A valid Gray-
 * code step gives +1 / -1; a double step (both channels changed, meaning an
 * edge was missed) gives 0 and increments the error counter, which feeds
 * FAULT_ENCODER_x.
 */
#ifndef QUAD_H
#define QUAD_H

#include <stdint.h>

typedef struct
{
    uint8_t  prev;   /* last (A << 1) | B, 2 bits */
    uint32_t errors; /* invalid transitions since reset */
} quad_t;

void    quad_init(quad_t * p_q, uint8_t ab_val);
int32_t quad_step(quad_t * p_q, uint8_t ab_val);

#endif /* QUAD_H */

/*** end of file ***/
