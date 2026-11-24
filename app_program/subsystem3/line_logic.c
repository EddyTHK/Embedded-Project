/** @file line_logic.c
 *
 * @brief Two-sensor line tracking (see line_logic.h).
 */
#include "line_logic.h"

/* 40 ms of same-side tape samples at 200 Hz */
#define SUSTAINED_TURN_MIN_STEPS (8)
#define BEND_HOLD_FADE_MS        (30)

void
line_logic_init (line_logic_t * p_l, line_cfg_t const * p_cfg)
{
    *p_l     = (line_logic_t){ 0 };
    p_l->cfg = *p_cfg;
    /* Straddle: the car is placed centred, which reads all-white, so it
     * starts "on the line" instead of lost. */
    p_l->pos  = p_cfg->straddle ? LINE_POS_CENTRED : LINE_POS_LOST;
    p_l->lost = !p_cfg->straddle;
}

void
line_logic_step (line_logic_t * p_l, bool b_left_black, bool b_right_black,
                 int32_t dt_ms)
{
    int32_t mag;

    p_l->evt_lost  = false;
    p_l->evt_found = false;

    if (p_l->cfg.straddle)
    {
        int32_t gap_ms = p_l->missing_ms;

        /* Tape between the sensors: both white = centred, both black =
         * crossing a junction (hold straight), one black = the tape has
         * drifted under that sensor, steer toward it.  "Lost" looks the
         * same as "centred", so it is declared only after lost_ms with no
         * sensor touching the tape (end of line / car left the track).    */
        if (b_left_black || b_right_black)
        {
            p_l->missing_ms = 0;
            if (p_l->lost)
            {
                p_l->lost      = false;
                p_l->evt_found = true;
            }
        }
        if (b_left_black == b_right_black)
        {
            p_l->steer = 0;
            if (!b_left_black)
            {
                if (dt_ms > 0)
                {
                    /* Cast: widening, int32_t always fits int64_t. */
                    int64_t elapsed = (int64_t)p_l->missing_ms + dt_ms;
                    /* Cast: elapsed is clamped to INT32_MAX first, so it fits
                     * int32_t. */
                    p_l->missing_ms =
                        (elapsed > INT32_MAX) ? INT32_MAX : (int32_t)elapsed;
                }
                else
                {
                    p_l->last_tape_steer = 0;
                }
                if ((!p_l->lost) && (p_l->missing_ms >= p_l->cfg.lost_ms))
                {
                    p_l->lost     = true;
                    p_l->evt_lost = true;
                }
                if ((dt_ms <= 0) || p_l->lost ||
                    (p_l->missing_ms > p_l->steer_memory_ms))
                {
                    p_l->off_steps = 0;
                }
                /* White/white is ambiguous. Briefly ease out of the last
                 * correction instead of abruptly straightening on a bend.
                 * The live correction can decay before its growth resets. */
                if ((!p_l->lost) && (p_l->cfg.steer_release_ms > 0) &&
                    (p_l->missing_ms < p_l->cfg.steer_release_ms))
                {
                    int32_t remaining =
                        p_l->cfg.steer_release_ms - p_l->missing_ms;
                    /* Cast: widening, int32_t always fits int64_t. */
                    p_l->steer =
                        (int32_t)(((int64_t)p_l->last_tape_steer * remaining) /
                                  p_l->cfg.steer_release_ms);
                }
                /* Keep a small correction after a sustained turn, then
                 * taper it to zero before the hold window expires. */
                int32_t hold_remaining = p_l->bend_hold_ms - p_l->missing_ms;
                if ((dt_ms <= 0) || p_l->lost || (hold_remaining <= 0))
                {
                    p_l->bend_hold_steer = 0;
                }
                else if (p_l->bend_hold_steer != 0)
                {
                    int32_t held = p_l->bend_hold_steer;
                    if (hold_remaining < BEND_HOLD_FADE_MS)
                    {
                        /* Cast: widening, int32_t always fits int64_t. */
                        held = (int32_t)(((int64_t)held * hold_remaining) /
                                         BEND_HOLD_FADE_MS);
                    }
                    if (((held > 0) && (held > p_l->steer)) ||
                        ((held < 0) && (held < p_l->steer)))
                    {
                        p_l->steer = held;
                    }
                }
                else
                {
                    /* Nothing else to do. */
                }
            }
            else
            {
                p_l->off_steps = 0;
                p_l->last_tape_steer =
                    0; /* both black: crossing, hold straight */
                p_l->bend_hold_steer = 0;
            }
            p_l->pos = p_l->lost ? LINE_POS_LOST : LINE_POS_CENTRED;
            return;
        }
        {
            int32_t side = b_left_black ? 1 : -1;
            int64_t magnitude;

            p_l->pos =
                b_left_black ? LINE_POS_RIGHT_OF_LINE : LINE_POS_LEFT_OF_LINE;
            if ((dt_ms <= 0) || (side != p_l->last_side) ||
                (gap_ms > p_l->steer_memory_ms))
            {
                p_l->off_steps = 0;
            }
            p_l->last_side = side;
            if (dt_ms <= 0)
            {
                p_l->steer           = 0;
                p_l->last_tape_steer = 0;
                p_l->bend_hold_steer = 0;
                return;
            }
            if (p_l->off_steps < INT32_MAX)
            {
                p_l->off_steps++;
            }
            /* Cast: widening, int32_t always fits int64_t. */
            magnitude = (int64_t)p_l->cfg.steer_base +
                        ((int64_t)p_l->cfg.steer_growth * p_l->off_steps);
            magnitude = (magnitude > p_l->cfg.steer_max) ? p_l->cfg.steer_max
                                                         : magnitude;
            bool b_sustained = p_l->off_steps >= SUSTAINED_TURN_MIN_STEPS;
            /* The boost is for live tape contact. Both-white release and
             * hold use the original correction. */
            /* Cast: magnitude is capped at cfg.steer_max (an int32_t), so it
             * fits int32_t. */
            p_l->last_tape_steer = side * (int32_t)magnitude;
            p_l->bend_hold_steer = ((p_l->bend_hold_ms > 0) && b_sustained)
                                       ? p_l->last_tape_steer / 3
                                       : 0;
            if (b_sustained && (p_l->bend_boost_pct > 0))
            {
                magnitude += (magnitude * p_l->bend_boost_pct) / 100;
                magnitude = (magnitude > p_l->cfg.steer_max)
                                ? p_l->cfg.steer_max
                                : magnitude;
            }
            /* Cast: magnitude is capped at cfg.steer_max (an int32_t), so it
             * fits int32_t. */
            p_l->steer = side * (int32_t)magnitude;
        }
        return;
    }

    if (b_left_black || b_right_black)
    {
        p_l->missing_ms = 0;
        if (p_l->lost)
        {
            p_l->lost      = false;
            p_l->evt_found = true;
        }
    }

    if (b_left_black && b_right_black)
    {
        p_l->pos       = LINE_POS_CENTRED;
        p_l->off_steps = 0;
        p_l->steer     = 0;
        return;
    }

    if (b_left_black)
    {
        p_l->pos       = LINE_POS_RIGHT_OF_LINE; /* line under left sensor */
        p_l->last_side = 1;
    }
    else if (b_right_black)
    {
        p_l->pos       = LINE_POS_LEFT_OF_LINE;
        p_l->last_side = -1;
    }
    else
    {
        p_l->missing_ms += dt_ms;
        if ((!p_l->lost) && (p_l->missing_ms >= p_l->cfg.lost_ms))
        {
            p_l->lost     = true;
            p_l->evt_lost = true;
            p_l->pos      = LINE_POS_LOST;
        }
    }

    /* Off-centre (or briefly missing): steer toward the last seen side,
     * harder the longer it takes. */
    p_l->off_steps++;
    mag        = p_l->cfg.steer_base + (p_l->cfg.steer_growth * p_l->off_steps);
    mag        = (mag > p_l->cfg.steer_max) ? p_l->cfg.steer_max : mag;
    p_l->steer = p_l->lost ? 0 : (p_l->last_side * mag);
}

void
junction_init (junction_t * p_j, int32_t confirm, int32_t rearm,
               int32_t approach_ms)
{
    p_j->confirm        = confirm;
    p_j->rearm          = rearm;
    p_j->approach_ms    = approach_ms;
    p_j->black_n        = 0;
    p_j->clear_n        = rearm;
    p_j->since_white_ms = 0;
    p_j->armed          = true;
    p_j->onset_ok       = false;
    p_j->evt_rejected   = false;
    p_j->rejected       = 0U;
    p_j->barcode_clear  = false;
}

void
junction_after_barcode (junction_t * p_j)
{
    p_j->barcode_clear = true;
    p_j->armed         = false;
    p_j->black_n       = 0;
    p_j->clear_n       = 0;
    p_j->onset_ok      = false;
    p_j->evt_rejected  = false;
}

bool
junction_step (junction_t * p_j, bool b_left_black, bool b_right_black,
               int32_t dt_ms)
{
    bool b_both = b_left_black && b_right_black;
    bool b_hit  = false;

    p_j->evt_rejected = false;
    if (p_j->barcode_clear)
    {
        p_j->clear_n = (!b_left_black && !b_right_black) ? p_j->clear_n + 1 : 0;
        if (p_j->clear_n >= p_j->rearm)
        {
            p_j->barcode_clear  = false;
            p_j->armed          = true;
            p_j->since_white_ms = 0;
        }
        return (false); /* no barcode-tail crossing may trigger a turn */
    }
    if (b_both)
    {
        if (0 == p_j->black_n)
        {
            p_j->onset_ok = (p_j->since_white_ms <= p_j->approach_ms);
        }
        p_j->black_n++;
        p_j->clear_n = 0;
    }
    else
    {
        p_j->black_n = 0;
        p_j->clear_n =
            (p_j->clear_n < p_j->rearm) ? (p_j->clear_n + 1) : p_j->clear_n;
    }
    if ((!b_left_black) && (!b_right_black))
    {
        p_j->since_white_ms = 0;
    }
    else if (p_j->since_white_ms < 100000)
    {
        p_j->since_white_ms += dt_ms;
    }
    else
    {
        /* saturated */
    }

    if ((p_j->black_n == p_j->confirm) && p_j->armed)
    {
        p_j->armed = false;
        if (p_j->onset_ok)
        {
            b_hit = true;
        }
        else
        {
            p_j->rejected++;
            p_j->evt_rejected = true;
        }
    }
    if (p_j->clear_n >= p_j->rearm)
    {
        p_j->armed = true;
    }
    return (b_hit);
}

/*** end of file ***/
