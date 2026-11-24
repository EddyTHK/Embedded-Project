/** @file barcode_frame.h
 * @brief CR1 barcode-map packing: 5-bit letter codes and the 3-byte MQTT
 * frame.  Pure functions with no kernel or lwIP dependency, so both the
 * line task and the radio service (car_net.c) can include it.
 *
 * Word layout: bits 0-4 left, 5-9 right, 10-14 straight, 15-19 U-turn.
 * Code 1..26 = 'A'..'Z', 0 = not assigned.
 * Frame: 3 bytes MSB first, left 5 | right 5 | straight 5 | U-turn 5 |
 * 4 zero bits.
 */
#ifndef BARCODE_FRAME_H
#define BARCODE_FRAME_H

#include <stdbool.h>
#include <stdint.h>

#define BARCODE_MAP_FRAME_BYTES (3U)
#define BARCODE_MAP_CODE_BITS   (5U)
#define BARCODE_MAP_CODE_MASK   (0x1FUL)
#define BARCODE_MAP_ROLES       (4U)

/* 'A'..'Z' -> 1..26; anything else -> 0. */
static inline uint32_t
barcode_map_code (uint8_t letter)
{
    uint32_t code = 0U;

    if ((letter >= (uint8_t)'A') && (letter <= (uint8_t)'Z'))
    {
        /* Cast: widening, uint8_t always fits uint32_t. */
        code = ((uint32_t)letter - (uint32_t)'A') + 1U;
    }
    return (code);
}

/* Shared word -> 3-byte MQTT frame. */
static inline void
barcode_map_encode (uint32_t word, uint8_t * p_frame)
{
    uint32_t bits = 0U;

    for (uint32_t idx = 0U; idx < BARCODE_MAP_ROLES; idx++)
    {
        bits =
            (bits << BARCODE_MAP_CODE_BITS) |
            ((word >> (BARCODE_MAP_CODE_BITS * idx)) & BARCODE_MAP_CODE_MASK);
    }
    bits <<= 4U; /* 20 code bits + 4 zero bits = 24 bits */
    /* Casts: each byte is masked to 8 bits. */
    p_frame[0] = (uint8_t)((bits >> 16U) & 0xFFUL);
    /* Cast: masked to 8 bits, fits uint8_t. */
    p_frame[1] = (uint8_t)((bits >> 8U) & 0xFFUL);
    /* Cast: masked to 8 bits, fits uint8_t. */
    p_frame[2] = (uint8_t)(bits & 0xFFUL);
}

/* 3-byte MQTT frame -> four ASCII letters; false if a code is not 1..26 or
 * the 4 padding bits are not zero. */
static inline bool
barcode_map_decode (uint8_t const * p_frame, uint8_t letters[4])
{
    /* Casts: widening, uint8_t always fits uint32_t. */
    uint32_t bits = ((uint32_t)p_frame[0] << 16U) |
                    ((uint32_t)p_frame[1] << 8U) | (uint32_t)p_frame[2];
    bool     b_ok = (0U == (bits & 0xFU));

    for (uint32_t idx = 0U; idx < BARCODE_MAP_ROLES; idx++)
    {
        uint32_t code = (bits >> (19U - (BARCODE_MAP_CODE_BITS * idx))) &
                        BARCODE_MAP_CODE_MASK;

        if ((0U == code) || (code > 26U))
        {
            b_ok = false;
        }
        /* Cast: code <= 31, so 'A' - 1 + code < 128 fits uint8_t. */
        letters[idx] = (uint8_t)(((uint32_t)'A' - 1U) + code);
    }
    return (b_ok);
}

#endif /* BARCODE_FRAME_H */

/*** end of file ***/
