/** @file barcode_map.h
 * @brief Barcode letter -> movement mapping (CR1: 4 x 5-bit letter codes).
 *
 * One shared word, written by the radio service (MQTT builds) or the line
 * task at start-up (USB builds), read by the line task.  Bits 0-4 hold the
 * letter for left, 5-9 right, 10-14 straight, 15-19 U-turn.  A letter code
 * is 1..26 for 'A'..'Z'; zero means "not assigned", so a zero word means
 * no movement mapping at all.
 *
 * MQTT frame (robot/barcode/map and robot/barcode/map/status), 3 bytes,
 * MSB first: left 5 | right 5 | straight 5 | U-turn 5 | 4 zero bits.
 * Three zero bytes on the status topic mean "unconfigured".
 */
#ifndef BARCODE_MAP_H
#define BARCODE_MAP_H

#include <stdbool.h>
#include "car_status.h"
#include "car_atomic.h"
#include "barcode_frame.h"

/* Validate four distinct letters A-Z and store them; false leaves the old
 * mapping in place. */
static inline bool
barcode_map_apply (uint8_t const letters[4])
{
    uint32_t word = 0U;
    bool     b_ok = true;

    for (uint32_t idx = 0U; idx < BARCODE_MAP_ROLES; idx++)
    {
        uint32_t code = barcode_map_code(letters[idx]);

        if (0U == code)
        {
            b_ok = false;
        }
        for (uint32_t jdx = 0U; jdx < idx; jdx++)
        {
            if (letters[idx] == letters[jdx])
            {
                b_ok = false;
            }
        }
        word |= code << (BARCODE_MAP_CODE_BITS * idx);
    }
    if (b_ok)
    {
        car_atomic_write(&g_barcode_map, word);
    }
    return (b_ok);
}

static inline nav_cmd_t
barcode_map_lookup (char symbol)
{
    uint32_t word = car_atomic_read(&g_barcode_map);
    /* Cast: char holds an ASCII letter; any other value gives code 0. */
    uint32_t  code = barcode_map_code((uint8_t)symbol);
    nav_cmd_t cmd  = NAV_CMD_NONE;

    for (uint32_t idx = 0U; (0U != code) && (idx < BARCODE_MAP_ROLES); idx++)
    {
        if (code ==
            ((word >> (BARCODE_MAP_CODE_BITS * idx)) & BARCODE_MAP_CODE_MASK))
        {
            /* Cast: idx < 4, so the sum is a valid nav_cmd_t (L, R, S, U). */
            cmd = (nav_cmd_t)(idx + (uint32_t)NAV_CMD_TURN_LEFT);
        }
    }
    return (cmd);
}

#endif /* BARCODE_MAP_H */

/*** end of file ***/
