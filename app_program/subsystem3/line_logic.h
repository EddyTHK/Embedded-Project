/** @file line_logic.h
 *
 * @brief Two-sensor line tracking (pure logic, host-testable).
 *
 * Inside-tape mounting: both black = centred, both white = missing.
 * Straddle mounting: tape between tips, both white = centred or missing;
 * one black requests a correction, both black holds straight at a crossing.
 * Straddle lost_ms is an ambiguity guard, not proof the car left the tape.
 * With zero active time, straddle steering stays zero and its growth resets.
 * Brief straddle white/white intervals decay the last correction to zero
 * within steer_release_ms; this cannot distinguish centred from off-track.
 * An enabled steer_memory_ms lets the same side resume growth after a gap.
 * In normal following, a sustained correction can also carry a small turn
 * through a short both-white gap until a sensor sees tape again.
 * A change of correction side restarts growth from the initial correction.
 * Steering sign: positive = turn left (left wheel slower).
 */
#ifndef LINE_LOGIC_H
#define LINE_LOGIC_H

#include <stdint.h>
#include <stdbool.h>
#include "car_status.h"

typedef struct
{
    int32_t steer_base;   /* mm/s as soon as one sensor leaves the line */
    int32_t steer_growth; /* extra mm/s per step while still off-centre */
    int32_t steer_max;
    int32_t lost_ms;
    bool    straddle;         /* sensors either side of the tape */
    int32_t steer_release_ms; /* straddle: decay after last tape detection; 0
                                 disables */
} line_cfg_t;

typedef struct
{
    line_cfg_t cfg;
    line_pos_t pos;
    int32_t    last_side; /* +1 line last seen on the left, -1 right    */
    int32_t    off_steps;
    int32_t    missing_ms;
    int32_t    steer_memory_ms; /* active white-gap memory window; 0 disables */
    int32_t    bend_hold_ms; /* active both-white steering window; 0 disables */
    int32_t bend_hold_steer; /* gentle correction saved from a sustained turn */
    int32_t bend_boost_pct;  /* extra steering on sustained tape contact; 0
                                disables */
    int32_t steer;
    int32_t
         last_tape_steer; /* base correction for the next both-white release */
    bool lost;
    bool evt_lost; /* one-shot outputs for this step              */
    bool evt_found;
} line_logic_t;

void line_logic_init(line_logic_t * p_l, line_cfg_t const * p_cfg);
/** @param left_black/right_black  sensor sees tape; @param dt_ms step */
void line_logic_step(line_logic_t * p_l, bool b_left_black, bool b_right_black,
                     int32_t dt_ms);

/*
 * Junction (cross line) detector for the straddle layout: both sensors on
 * tape for `confirm` samples.  2026-10-29 v16 run: on a tight curve the
 * tape lay under both sensors again and again (~25 false "junctions" in
 * 0.9 m).  On a curve one sensor has been on the tape continuously before
 * both go black; at a real crossing the car arrives centred, so both were
 * white shortly before.  A both-black episode therefore only counts if a
 * white/white sample was seen within `approach_ms` before it began.
 */
typedef struct
{
    int32_t  confirm;     /* both-black samples needed                  */
    int32_t  rearm;       /* not-both-black samples before the next one */
    int32_t  approach_ms; /* white/white must be this recent at onset   */
    int32_t  black_n;
    int32_t  clear_n;
    int32_t  since_white_ms;
    bool     armed;
    bool     onset_ok;
    bool     evt_rejected;  /* one-shot: an episode was ignored (curve)    */
    uint32_t rejected;      /* count of ignored episodes (diagnostic)      */
    bool     barcode_clear; /* after decode, require both white before rearm */
} junction_t;

void junction_init(junction_t * p_j, int32_t confirm, int32_t rearm,
                   int32_t approach_ms);
void junction_after_barcode(junction_t * p_j);
/** Returns true once per both-black episode that passes the approach gates. */
bool junction_step(junction_t * p_j, bool b_left_black, bool b_right_black,
                   int32_t dt_ms);

#endif /* LINE_LOGIC_H */

/*** end of file ***/
