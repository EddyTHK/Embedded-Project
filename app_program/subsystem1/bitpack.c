/** @file bitpack.c
 *
 * @brief Portable MSB-first bit-stream writer/reader (see bitpack.h).
 */
#include <stddef.h>
#include <string.h>
#include "bitpack.h"

#define BITS_PER_BYTE  (8U)
#define MAX_FIELD_BITS (32U)

/*!
 * @brief Attach a buffer.  The buffer is zeroed so put() only needs OR.
 */
void
bitpack_init (bitpack_t * p_bp, uint8_t * p_buf, uint16_t len_bytes)
{
    p_bp->p_buf  = p_buf;
    p_bp->p_rbuf = p_buf;
    /* Cast: len_bytes is a frame size (at most 21 bytes), so len_bytes * 8
     * fits uint16_t. */
    p_bp->cap_bits = (uint16_t)(len_bytes * BITS_PER_BYTE);
    p_bp->pos_bits = 0U;
    p_bp->b_error  = false;
    /* Cast: result deliberately unused. */
    (void)memset(p_buf, 0, len_bytes);
}

/*!
 * @brief Attach a read-only buffer for decoding (never modified).
 */
void
bitpack_init_reader (bitpack_t * p_bp, uint8_t const * p_buf,
                     uint16_t len_bytes)
{
    p_bp->p_buf  = NULL;
    p_bp->p_rbuf = p_buf;
    /* Cast: len_bytes is a frame size (at most 21 bytes), so len_bytes * 8
     * fits uint16_t. */
    p_bp->cap_bits = (uint16_t)(len_bytes * BITS_PER_BYTE);
    p_bp->pos_bits = 0U;
    p_bp->b_error  = false;
}

/*!
 * @brief Append the low @p n_bits of @p value, most significant bit first.
 *        Bits above n_bits are discarded (value is masked, never trusted).
 */
void
bitpack_put (bitpack_t * p_bp, uint32_t value, uint8_t n_bits)
{
    uint8_t bit;

    /* Cast: widening, uint16_t always fits uint32_t. */
    if ((NULL == p_bp->p_buf) || (0U == n_bits) || (n_bits > MAX_FIELD_BITS) ||
        ((uint32_t)p_bp->pos_bits + n_bits > p_bp->cap_bits))
    {
        p_bp->b_error = true;
        return;
    }

    for (bit = n_bits; bit > 0U; bit--)
    {
        if (((value >> (bit - 1U)) & 1U) != 0U)
        {
            /* Cast: 0x80 >> (0..7) is 1..128, fits uint8_t. */
            p_bp->p_buf[p_bp->pos_bits / BITS_PER_BYTE] |=
                (uint8_t)(0x80U >> (p_bp->pos_bits % BITS_PER_BYTE));
        }
        p_bp->pos_bits++;
    }
}

/*!
 * @brief Append a two's-complement signed value in @p n_bits.
 *        The caller must have range-checked/saturated the value.
 */
void
bitpack_put_signed (bitpack_t * p_bp, int32_t value, uint8_t n_bits)
{
    /* Cast: two's complement bit pattern; bitpack_put() keeps the low n_bits.
     */
    bitpack_put(p_bp, (uint32_t)value, n_bits);
}

/*!
 * @brief Read the next @p n_bits as an unsigned value.
 */
uint32_t
bitpack_get (bitpack_t * p_bp, uint8_t n_bits)
{
    uint32_t value = 0U;
    uint8_t  bit;

    /* Cast: widening, uint16_t always fits uint32_t. */
    if ((0U == n_bits) || (n_bits > MAX_FIELD_BITS) ||
        ((uint32_t)p_bp->pos_bits + n_bits > p_bp->cap_bits))
    {
        p_bp->b_error = true;
        return (0U);
    }

    for (bit = 0U; bit < n_bits; bit++)
    {
        uint8_t byte = p_bp->p_rbuf[p_bp->pos_bits / BITS_PER_BYTE];

        /* Cast: widening, unsigned int always fits uint32_t. */
        value =
            (value << 1U) |
            (uint32_t)((byte >> (7U - (p_bp->pos_bits % BITS_PER_BYTE))) & 1U);
        p_bp->pos_bits++;
    }

    return (value);
}

/*!
 * @brief Read the next @p n_bits and sign-extend from bit (n_bits - 1).
 */
int32_t
bitpack_get_signed (bitpack_t * p_bp, uint8_t n_bits)
{
    uint32_t raw  = bitpack_get(p_bp, n_bits);
    uint32_t sign = 1UL << (n_bits - 1U);

    /* (raw ^ sign) - sign sign-extends without implementation-defined shifts.
     */
    /* Cast: (raw ^ sign) - sign is the sign-extended field value (n_bits <=
     * 32), which lies in int32_t range. */
    return ((int32_t)((raw ^ sign) - sign));
}

/*!
 * @brief Bytes touched so far (rounded up).
 */
uint16_t
bitpack_bytes_used (bitpack_t const * p_bp)
{
    /* Cast: pos_bits is uint16_t, so (pos_bits + 7) / 8 fits uint16_t. */
    return (
        (uint16_t)((p_bp->pos_bits + (BITS_PER_BYTE - 1U)) / BITS_PER_BYTE));
}

/*** end of file ***/
