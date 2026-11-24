/** @file bitpack.h
 *
 * @brief Portable MSB-first bit-stream writer/reader.
 *
 * Used for every byte that leaves the car, so the wire format never depends
 * on compiler bit-field ordering, struct padding or CPU endianness.  The
 * Python decoder in tools/telem_decode.py implements the same rules.
 */
#ifndef BITPACK_H
#define BITPACK_H

#include <stdint.h>
#include <stdbool.h>

typedef struct
{
    uint8_t *       p_buf;    /* write buffer (NULL for a reader)      */
    uint8_t const * p_rbuf;   /* read buffer                           */
    uint16_t        cap_bits; /* buffer capacity in bits                */
    uint16_t        pos_bits; /* next bit to write / read               */
    bool            b_error;  /* set on overflow; sticky                */
} bitpack_t;

void     bitpack_init(bitpack_t * p_bp, uint8_t * p_buf, uint16_t len_bytes);
void     bitpack_init_reader(bitpack_t * p_bp, uint8_t const * p_buf,
                             uint16_t len_bytes);
void     bitpack_put(bitpack_t * p_bp, uint32_t value, uint8_t n_bits);
void     bitpack_put_signed(bitpack_t * p_bp, int32_t value, uint8_t n_bits);
uint32_t bitpack_get(bitpack_t * p_bp, uint8_t n_bits);
int32_t  bitpack_get_signed(bitpack_t * p_bp, uint8_t n_bits);
uint16_t bitpack_bytes_used(bitpack_t const * p_bp);

#endif /* BITPACK_H */

/*** end of file ***/
