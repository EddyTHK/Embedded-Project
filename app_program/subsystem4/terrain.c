/** @file terrain.c
 *
 * @brief Buddy 4 terrain / motion logic (see terrain.h).
 */
#include "terrain.h"

#define DDEG_90          (900)
#define DDEG_180         (1800)
#define DDEG_360         (3600)
#define Q15              (32768)
#define Q8               (256)
#define LP_SHIFT         (2) /* low-pass alpha = 1/4               */
#define FILT_SCALE       (16)
#define G_MM_S2          (9807)
#define STILL_RETRACT_MS (3000)
#define STILL_MM_Q8      (64) /* < 0.25 mm per sample = not moving  */
#define MAX_EVENTS       (4)

static int32_t
iabs (int32_t v_val)
{
    return ((v_val < 0) ? -v_val : v_val);
}

static int32_t
isqrt32 (uint32_t x_val)
{
    uint32_t res = 0U;
    uint32_t bit = 1UL << 30U;

    while (bit > x_val)
    {
        bit >>= 2U;
    }
    while (bit != 0U)
    {
        if (x_val >= res + bit)
        {
            x_val -= res + bit;
            res = (res >> 1U) + bit;
        }
        else
        {
            res >>= 1U;
        }
        bit >>= 2U;
    }
    /* Cast: the square root of a uint32_t is below 65536, fits int32_t. */
    return ((int32_t)res);
}

/* atan(r) for 0 <= r <= 1 (Q15), deci-degrees.  Approximation
 * atan(r) ~ r*(pi/4) + 0.273*r*(1-r): max error ~0.22 deg.              */
static int32_t
atan_unit_ddeg (int32_t r_q15)
{
    /* Cast: widening, int32_t always fits int64_t. */
    int64_t lin = ((int64_t)r_q15 * 450) / Q15; /* (pi/4) in ddeg */
    /* Cast: widening, int32_t always fits int64_t. */
    int64_t corr = ((int64_t)r_q15 * (Q15 - r_q15) / Q15) * 156 /
                   Q15; /* 0.273 rad = 15.64 deg */

    /* Cast: for 0 <= r <= 1 the result is 0..450 deci-degrees, fits int32_t.
     */
    return ((int32_t)(lin + corr));
}

int32_t
terrain_atan2_ddeg (int32_t y_val, int32_t x_val)
{
    int32_t ax_val = iabs(x_val);
    int32_t ay_val = iabs(y_val);
    int32_t a_val;

    if ((0 == ax_val) && (0 == ay_val))
    {
        return (0);
    }
    if (ax_val >= ay_val)
    {
        /* Cast: widening, int32_t always fits int64_t. */
        a_val = atan_unit_ddeg((int32_t)(((int64_t)ay_val * Q15) / ax_val));
    }
    else
    {
        /* Cast: widening, int32_t always fits int64_t. */
        a_val = DDEG_90 -
                atan_unit_ddeg((int32_t)(((int64_t)ax_val * Q15) / ay_val));
    }
    if (x_val < 0)
    {
        a_val = DDEG_180 - a_val;
    }
    return ((y_val < 0) ? -a_val : a_val);
}

/* sin for -900..900 ddeg via Bhaskara I approximation (error < 0.0016). */
int32_t
terrain_sin_q15 (int32_t ddeg)
{
    int32_t d_val = iabs(ddeg);
    int64_t p_val;
    int64_t s_val;

    d_val = (d_val > DDEG_90) ? DDEG_90 : d_val;
    /* sin(x) ~ 4x(180-x) / (40500 - x(180-x)) in degrees; in ddeg the
     * constant 40500 becomes 5*1800^2/4 = 4,050,000.                       */
    /* Cast: widening, int32_t always fits int64_t. */
    p_val = (int64_t)d_val * (DDEG_180 - d_val);
    s_val = (4 * p_val * Q15) / (((5LL * DDEG_180 * DDEG_180) / 4) - p_val);
    /* Cast: |s_val| <= Q15 (32768), fits int32_t. */
    return ((int32_t)((ddeg < 0) ? -s_val : s_val));
}

void
terrain_init (terrain_t * p_t, terrain_cfg_t const * p_cfg)
{
    *p_t       = (terrain_t){ 0 };
    p_t->cfg   = *p_cfg;
    p_t->state = TERRAIN_MONITORING;
    /* Cast: constant fits uint8_t. */
    p_t->best_mm = (uint8_t)CAR_HUMP_INVALID_MM;
    p_t->mmin[0] = 32767;
    p_t->mmin[1] = 32767;
    p_t->mmax[0] = -32768;
    p_t->mmax[1] = -32768;
}

static void
emit (terrain_out_evt_t p_out[MAX_EVENTS], int32_t * p_n, terrain_evt_t evt,
      int32_t height_mm, bool b_valid, bool b_provisional)
{
    if (*p_n < MAX_EVENTS)
    {
        p_out[*p_n].evt = evt;
        /* Cast: constant fits int32_t. */
        p_out[*p_n].height_mm =
            (uint8_t)((height_mm < 0) ? 0
                                      : ((height_mm > (int32_t)CAR_HUMP_MAX_MM)
                                             ? (int32_t)CAR_HUMP_MAX_MM
                                             : height_mm));
        p_out[*p_n].valid       = b_valid;
        p_out[*p_n].provisional = b_provisional;
        (*p_n)++;
    }
}

static void
retract (terrain_t * p_t, terrain_out_evt_t p_out[MAX_EVENTS], int32_t * p_n,
         uint8_t why)
{
    p_t->discard_why = why;
    /* Cast: constant fits int32_t. */
    emit(p_out, p_n, TERRAIN_EVT_HUMP_COMPLETE, (int32_t)CAR_HUMP_INVALID_MM,
         false, false);
    p_t->state       = TERRAIN_MONITORING;
    p_t->confirm_cnt = 0;
}

static bool
is_level (terrain_t const * p_t)
{
    return ((iabs(p_t->pitch) < p_t->cfg.exit_ddeg) &&
            (iabs(p_t->roll) < p_t->cfg.exit_ddeg));
}

/* Hump finished: report the largest of three height estimates.
 * - path: integral of sin(pitch) x distance - right when the hump is longer
 *   than the car, so the body follows the slope;
 * - tilt: wheelbase x sin(peak |pitch|) - a hump shorter than the car lifts
 *   one end at a time (2026-10-29 car log: path read 3 mm);
 * - roll: track x sin(peak |roll|) - a hump under one side only (the
 *   course hump is on the right side).
 * For a rigid car each estimate can only read LOW outside its own case
 * (e.g. sin(pitch) = (h_front - h_rear) / wheelbase <= H / wheelbase), so
 * the largest one is reported.  Tipping the car by hand breaks this.     */
static void
finish (terrain_t * p_t, terrain_out_evt_t p_out[MAX_EVENTS], int32_t * p_n)
{
    terrain_cfg_t const * p_c = &p_t->cfg;
    int32_t               tilt =
        (p_t->max_pitch > -p_t->min_pitch) ? p_t->max_pitch : -p_t->min_pitch;
    /* Cast: widening, int32_t always fits int64_t. */
    int32_t h_tilt =
        (p_c->wheelbase_mm > 0)
            ? (int32_t)(((int64_t)p_c->wheelbase_mm * terrain_sin_q15(tilt)) /
                        Q15)
            : 0;
    /* Cast: widening, int32_t always fits int64_t. */
    int32_t h_roll = (p_c->track_mm > 0)
                         ? (int32_t)(((int64_t)p_c->track_mm *
                                      terrain_sin_q15(p_t->max_roll)) /
                                     Q15)
                         : 0;
    int32_t h_path = p_t->peak_q8 / Q8;
    int32_t h_val  = h_path;
    bool    b_ok;

    /* One-sided hump (clear roll): use the roll estimate, not the pitch
     * one.  2026-10-29 course runs over a 10 mm right-side hump: roll gave
     * 8-9 mm, consistent with the geometry (roll = asin(h / track)), but
     * pitch peaked at -7.8..-10.2 deg where the geometry allows ~3 deg,
     * so the pitch estimate read 12-13 mm.                             */
    if (p_t->max_roll >= TERRAIN_ONE_SIDE_DDEG)
    {
        h_val = (h_roll > h_val) ? h_roll : h_val;
    }
    else
    {
        h_val = (h_tilt > h_val) ? h_tilt : h_val;
    }
    b_ok           = p_t->calibrated && (h_val >= p_c->min_rise_mm);
    p_t->h_path_mm = h_path;
    p_t->h_tilt_mm = h_tilt;
    p_t->h_roll_mm = h_roll;

    /* 2026-10-30 run: the car was tipped (pitch 54 deg, roll 55 deg) and
     * stored a 47 mm "hump" as the highest peak.  A drivable hump never
     * leans the car sideways past the tilt alarm (the 10 mm course hump
     * leans it ~5 deg), and no hump tips it nose-up/down past twice that,
     * so such a sequence is discarded.                                    */
    /* 2026-10-30 run with NO hump on the course: steering jerks leaned the
     * car 3.4-3.8 deg for under ~70 mm and were reported as 6-7 mm humps.
     * Every real pass over the 10 mm course hump leaned it 4.4-5.4 deg over
     * roughly 200 mm.  Short or weak one-sided "humps" are discarded.     */
    if ((p_t->max_roll >= TERRAIN_ONE_SIDE_DDEG) &&
        ((p_t->len_q8 < (TERRAIN_MIN_LEN_MM * Q8)) ||
         (p_t->max_roll < TERRAIN_ONE_SIDE_MIN_DDEG)))
    {
        p_t->discard_why = TERRAIN_DISCARD_ROCKING;
        /* Cast: constant fits int32_t. */
        emit(p_out, p_n, TERRAIN_EVT_HUMP_COMPLETE,
             (int32_t)CAR_HUMP_INVALID_MM, false, false);
        p_t->state       = TERRAIN_MONITORING;
        p_t->confirm_cnt = 0;
        return;
    }
    if ((p_t->max_roll > p_c->tilt_ddeg) || (tilt > (2 * p_c->tilt_ddeg)))
    {
        p_t->discard_why = TERRAIN_DISCARD_TIPPED;
        /* Cast: constant fits int32_t. */
        emit(p_out, p_n, TERRAIN_EVT_HUMP_COMPLETE,
             (int32_t)CAR_HUMP_INVALID_MM, false, false);
        p_t->state       = TERRAIN_MONITORING;
        p_t->confirm_cnt = 0;
        return;
    }

    /* Casts: constant fits uint8_t; widening, uint8_t always fits int32_t. */
    if (b_ok && (((uint8_t)CAR_HUMP_INVALID_MM == p_t->best_mm) ||
                 (h_val > (int32_t)p_t->best_mm)))
    {
        /* Cast: constant fits int32_t. */
        p_t->best_mm = (uint8_t)((h_val > (int32_t)CAR_HUMP_MAX_MM)
                                     ? (int32_t)CAR_HUMP_MAX_MM
                                     : h_val);
    }
    p_t->discard_why = b_ok ? TERRAIN_DISCARD_NONE : TERRAIN_DISCARD_TOO_SMALL;
    /* Cast: constant fits int32_t. */
    emit(p_out, p_n, TERRAIN_EVT_HUMP_COMPLETE,
         b_ok ? h_val : (int32_t)CAR_HUMP_INVALID_MM, b_ok, false);
    p_t->state       = TERRAIN_MONITORING;
    p_t->confirm_cnt = 0;
}

static void
hump_step (terrain_t * p_t, terrain_in_t const * p_in,
           terrain_out_evt_t p_out[MAX_EVENTS], int32_t * p_n)
{
    terrain_cfg_t const * p_c    = &p_t->cfg;
    int32_t               ds_val = p_in->ds_mm_q8;
    bool                  b_tilt_in;

    if (TERRAIN_MONITORING == p_t->state)
    {
        /* Only arm after level ground: resuming mid-slope (e.g. after a
         * retraction) must not start a partial "hump" measurement.        */
        if (!p_t->armed)
        {
            p_t->confirm_cnt = is_level(p_t) ? (p_t->confirm_cnt + 1) : 0;
            if (p_t->confirm_cnt >= p_c->confirm)
            {
                p_t->armed       = true;
                p_t->confirm_cnt = 0;
            }
            return;
        }
        /* Rise is accumulated from the moment the nose starts to lift
         * (pitch > exit), so the part of the climb used to confirm the
         * ascent is not lost.  2026-10-29 car log: a hand-pushed hump
         * read "rise so far 0-2 mm" because integration began only after
         * three consecutive >4 deg samples WITH forward motion.          */
        if ((p_t->pitch > p_c->exit_ddeg) || (iabs(p_t->roll) > p_c->exit_ddeg))
        {
            /* Cast: widening, int32_t always fits int64_t. */
            p_t->pre_rise_q8 += (p_t->pitch > 0)
                                    ? (int32_t)(((int64_t)ds_val *
                                                 terrain_sin_q15(p_t->pitch)) /
                                                Q15)
                                    : 0;
            p_t->pre_len_q8 += iabs(ds_val);
            p_t->pre_max_pitch =
                (p_t->sp > p_t->pre_max_pitch) ? p_t->sp : p_t->pre_max_pitch;
            p_t->pre_max_roll = (iabs(p_t->sr) > p_t->pre_max_roll)
                                    ? iabs(p_t->sr)
                                    : p_t->pre_max_roll;
        }
        else
        {
            p_t->pre_rise_q8   = 0;
            p_t->pre_len_q8    = 0;
            p_t->pre_max_pitch = 0;
            p_t->pre_max_roll  = 0;
        }
        /* Nose up, or one side up (a hump under one wheel - 2026-10-29
         * course: the hump is only on the right side).  Paused samples
         * (ds == 0) neither confirm nor cancel.                           */
        /* 2026-10-29 course runs: the right-side hump tips the car NOSE
         * DOWN (-7..-10 deg) while the roll only just passes 4 deg, so one
         * of three passes was missed.  Nose-down now starts it too, but
         * only with some roll (one side up): nose-down with the car level
         * sideways is just the far side of a full-width hump.            */
        b_tilt_in = (p_t->pitch > p_c->enter_ddeg) ||
                    (iabs(p_t->roll) > p_c->enter_ddeg) ||
                    ((p_t->pitch < -p_c->enter_ddeg) &&
                     (iabs(p_t->roll) > p_c->exit_ddeg));
        if (b_tilt_in && (ds_val > 0))
        {
            p_t->confirm_cnt++;
        }
        else if ((!b_tilt_in) || (ds_val < 0))
        {
            p_t->confirm_cnt = 0;
        }
        else
        {
            /* stationary on the slope: hold */
        }
        if (p_t->confirm_cnt >= p_c->confirm)
        {
            p_t->state       = TERRAIN_HUMP_ASCENT;
            p_t->rise_q8     = (p_t->pre_rise_q8 > 0) ? p_t->pre_rise_q8 : 0;
            p_t->peak_q8     = p_t->rise_q8;
            p_t->len_q8      = p_t->pre_len_q8;
            p_t->still_ms    = 0;
            p_t->back_q8     = 0;
            p_t->confirm_cnt = 0;
            p_t->armed       = false;
            p_t->discard_why = TERRAIN_DISCARD_NONE;
            p_t->max_pitch =
                (p_t->pre_max_pitch > p_t->sp) ? p_t->pre_max_pitch : p_t->sp;
            p_t->min_pitch = 0;
            p_t->max_roll  = (p_t->pre_max_roll > iabs(p_t->sr))
                                 ? p_t->pre_max_roll
                                 : iabs(p_t->sr);
            emit(p_out, p_n, TERRAIN_EVT_HUMP_ASCENT, 0, false, true);
        }
        return;
    }

    /* Inside a hump: integrate rise along the travelled path. */
    /* Cast: widening, int32_t always fits int64_t. */
    p_t->rise_q8 +=
        (int32_t)(((int64_t)ds_val * terrain_sin_q15(p_t->pitch)) / Q15);
    p_t->len_q8 += iabs(ds_val);
    p_t->peak_q8 = (p_t->rise_q8 > p_t->peak_q8) ? p_t->rise_q8 : p_t->peak_q8;
    p_t->still_ms =
        (iabs(ds_val) < STILL_MM_Q8) ? (p_t->still_ms + p_in->dt_ms) : 0;

    p_t->back_q8 += (ds_val < 0) ? -ds_val : 0;
    /* Extremes from the slower-filtered angles: a jolt on the hump must
     * not set the peak (2026-10-29: roll peaked 8.1 deg on a 10 mm hump
     * that can only lean the car ~5 deg).                                */
    p_t->max_pitch = (p_t->sp > p_t->max_pitch) ? p_t->sp : p_t->max_pitch;
    p_t->min_pitch = (p_t->sp < p_t->min_pitch) ? p_t->sp : p_t->min_pitch;
    p_t->max_roll =
        (iabs(p_t->sr) > p_t->max_roll) ? iabs(p_t->sr) : p_t->max_roll;
    if (p_t->len_q8 > (p_c->max_len_mm * Q8))
    {
        retract(p_t, p_out, p_n, TERRAIN_DISCARD_TOO_LONG);
        return;
    }
    if (p_t->still_ms > STILL_RETRACT_MS)
    {
        retract(p_t, p_out, p_n, TERRAIN_DISCARD_STOPPED);
        return;
    }
    if (p_t->back_q8 > (TERRAIN_BACK_MM * Q8))
    {
        retract(p_t, p_out, p_n,
                TERRAIN_DISCARD_REVERSED); /* small roll-backs allowed */
        return;
    }

    switch (p_t->state)
    {
        case TERRAIN_HUMP_ASCENT:
            if (p_t->pitch < p_c->exit_ddeg)
            {
                p_t->state = TERRAIN_HUMP_PEAK;
                emit(p_out, p_n, TERRAIN_EVT_HUMP_PEAK, p_t->peak_q8 / Q8, true,
                     true);
            }
            break;

        case TERRAIN_HUMP_PEAK:
            if (p_t->pitch < -p_c->enter_ddeg)
            {
                p_t->state = TERRAIN_HUMP_DESCENT;
            }
            else if (p_t->pitch > p_c->enter_ddeg)
            {
                p_t->state = TERRAIN_HUMP_ASCENT; /* second rise: keep going */
            }
            else
            {
                /* Level again without a nose-down phase: a bump under one
                 * side, or a plateau at the top.  Finish the same way.   */
                p_t->confirm_cnt = is_level(p_t) ? (p_t->confirm_cnt + 1) : 0;
                if (p_t->confirm_cnt >= p_c->confirm)
                {
                    finish(p_t, p_out, p_n);
                }
            }
            break;

        case TERRAIN_HUMP_DESCENT:
        default:
            p_t->confirm_cnt = is_level(p_t) ? (p_t->confirm_cnt + 1) : 0;
            if (p_t->confirm_cnt >= p_c->confirm)
            {
                finish(p_t, p_out, p_n);
            }
            break;
    }
}

static void
heading_step (terrain_t * p_t, terrain_in_t const * p_in,
              terrain_out_evt_t p_out[MAX_EVENTS], int32_t * p_n)
{
    int32_t cx_val;
    int32_t cy_val;
    int32_t h_val;
    int32_t dh_val;

    if (!p_in->mag_ok)
    {
        return;
    }
    /* 2026-10-29 car log: raw magnetometer noise made the heading jitter
     * +/-10 deg on a straight line, so "turning" fired constantly.  The
     * field is now low-passed before atan2.                               */
    if (!p_t->mag_init)
    {
        /* Cast: widening, int16_t always fits int32_t. */
        p_t->fmx = (int32_t)p_in->mx * FILT_SCALE;
        /* Cast: widening, int16_t always fits int32_t. */
        p_t->fmy      = (int32_t)p_in->my * FILT_SCALE;
        p_t->mag_init = true;
    }
    /* Cast: widening, int16_t always fits int32_t. */
    p_t->fmx += (((int32_t)p_in->mx * FILT_SCALE) - p_t->fmx) >> LP_SHIFT;
    /* Cast: widening, int16_t always fits int32_t. */
    p_t->fmy += (((int32_t)p_in->my * FILT_SCALE) - p_t->fmy) >> LP_SHIFT;
    {
        /* Running hard-iron calibration on the filtered field (improves
         * as the car turns; noise no longer widens the span).          */
        /* Casts: fmx / FILT_SCALE is a low-pass of int16_t samples, so it
         * stays in int16_t range. */
        int16_t mx_val = (int16_t)(p_t->fmx / FILT_SCALE);
        /* Cast: fmy / FILT_SCALE is a low-pass of int16_t samples, so it stays
         * in int16_t range. */
        int16_t my_val = (int16_t)(p_t->fmy / FILT_SCALE);

        p_t->mmin[0] = (mx_val < p_t->mmin[0]) ? mx_val : p_t->mmin[0];
        p_t->mmax[0] = (mx_val > p_t->mmax[0]) ? mx_val : p_t->mmax[0];
        p_t->mmin[1] = (my_val < p_t->mmin[1]) ? my_val : p_t->mmin[1];
        p_t->mmax[1] = (my_val > p_t->mmax[1]) ? my_val : p_t->mmax[1];
    }
    /* Cast: widening, int16_t always fits int32_t. */
    cx_val =
        (p_t->fmx / FILT_SCALE) - (((int32_t)p_t->mmin[0] + p_t->mmax[0]) / 2);
    /* Cast: widening, int16_t always fits int32_t. */
    cy_val =
        (p_t->fmy / FILT_SCALE) - (((int32_t)p_t->mmin[1] + p_t->mmax[1]) / 2);

    h_val = terrain_atan2_ddeg(cy_val, cx_val);
    h_val = (h_val < 0) ? (h_val + DDEG_360) : h_val;
    /* Turn rate = heading change over the last 0.5 s (not per sample:
     * differentiating single samples amplified compass noise into false
     * "turning" on the car), then low-passed.                            */
    {
        int32_t slot = p_t->hist_n % TERRAIN_RATE_WINDOW;
        int32_t win_ms;
        int32_t rate = 0;

        if (p_t->hist_n >= TERRAIN_RATE_WINDOW)
        {
            dh_val = h_val - p_t->hist[slot];
            dh_val =
                (dh_val > DDEG_180)
                    ? (dh_val - DDEG_360)
                    : ((dh_val < -DDEG_180) ? (dh_val + DDEG_360) : dh_val);
            win_ms =
                TERRAIN_RATE_WINDOW * ((p_in->dt_ms > 0) ? p_in->dt_ms : 1);
            rate = (dh_val * 100) / win_ms; /* deg/s */
        }
        /* Cast: h_val is a heading of 0..3599 deci-degrees, fits int16_t. */
        p_t->hist[slot] = (int16_t)h_val;
        p_t->hist_n     = (p_t->hist_n < (2 * TERRAIN_RATE_WINDOW))
                              ? (p_t->hist_n + 1)
                              : (TERRAIN_RATE_WINDOW +
                                 ((p_t->hist_n + 1) % TERRAIN_RATE_WINDOW));
        p_t->turn_rate_dps += (rate - p_t->turn_rate_dps) / 4;
    }
    p_t->heading_ddeg = h_val;

    /* An uncalibrated compass gives a meaningless heading: no TURNING. */
    if ((!p_t->turning) && terrain_compass_ready(p_t) &&
        (iabs(p_t->turn_rate_dps) > p_t->cfg.turn_rate_dps))
    {
        p_t->turning = true;
        emit(p_out, p_n, TERRAIN_EVT_TURNING, 0, true, false);
    }
    else if (p_t->turning &&
             (iabs(p_t->turn_rate_dps) < (p_t->cfg.turn_rate_dps / 2)))
    {
        p_t->turning = false;
    }
    else
    {
        /* no change */
    }
}

bool
terrain_compass_ready (terrain_t const * p_t)
{
    /* Cast: widening, int16_t always fits int32_t. */
    return ((((int32_t)p_t->mmax[0] - p_t->mmin[0]) >= p_t->cfg.mag_span) &&
            (((int32_t)p_t->mmax[1] - p_t->mmin[1]) >= p_t->cfg.mag_span));
}

/* Inversion relative to the calibrated upright gravity vector. This uses
 * its own RAW accelerometer filter: airborne encoder acceleration must not
 * alter the stop decision. Ordinary upright hump tilt has a positive dot
 * product; the 120-degree threshold requires a clearly negative one.
 * Both raw and filtered magnitude must be plausible gravity readings. */
static bool
lift_gravity_ok (terrain_t const * p_t, int32_t magnitude)
{
    /* Cast: widening, int32_t always fits int64_t. */
    int64_t mg_val = (int64_t)magnitude * 1000;

    /* Cast: widening, int32_t always fits int64_t. */
    return ((mg_val >= ((int64_t)p_t->g_counts * p_t->cfg.lift_min_mg)) &&
            (mg_val <= ((int64_t)p_t->g_counts * p_t->cfg.lift_max_mg)));
}

static int32_t
lift_magnitude (int32_t x_val, int32_t y_val, int32_t z_val)
{
    /* Cast: widening, int32_t always fits int64_t. */
    return (
        isqrt32((uint32_t)(((int64_t)x_val * x_val) + ((int64_t)y_val * y_val) +
                           ((int64_t)z_val * z_val))));
}

static bool
lift_step (terrain_t * p_t, terrain_in_t const * p_in)
{
    int32_t x_val;
    int32_t y_val;
    int32_t z_val;
    int32_t magnitude;
    int64_t dot;

    if (p_t->lifted || (p_t->cfg.lift_confirm <= 0) || (p_in->dt_ms <= 0))
    {
        return (false);
    }
    magnitude = lift_magnitude(p_in->ax, p_in->ay, p_in->az);
    if (!lift_gravity_ok(p_t, magnitude))
    {
        p_t->lift_count = 0;
        return (false); /* do not filter a landing jolt */
    }
    /* Cast: widening, int16_t always fits int32_t. */
    p_t->lift_fx += (((int32_t)p_in->ax * FILT_SCALE) - p_t->lift_fx) / 4;
    /* Cast: widening, int16_t always fits int32_t. */
    p_t->lift_fy += (((int32_t)p_in->ay * FILT_SCALE) - p_t->lift_fy) / 4;
    /* Cast: widening, int16_t always fits int32_t. */
    p_t->lift_fz += (((int32_t)p_in->az * FILT_SCALE) - p_t->lift_fz) / 4;
    x_val     = p_t->lift_fx / FILT_SCALE;
    y_val     = p_t->lift_fy / FILT_SCALE;
    z_val     = p_t->lift_fz / FILT_SCALE;
    magnitude = lift_magnitude(x_val, y_val, z_val);
    /* Cast: widening, int32_t always fits int64_t. */
    dot = ((int64_t)x_val * p_t->rest_ax) + ((int64_t)y_val * p_t->rest_ay) +
          ((int64_t)z_val * p_t->rest_az);
    /* Cast: widening, int32_t always fits int64_t. */
    if (lift_gravity_ok(p_t, magnitude) &&
        ((dot * 1000) <=
         ((int64_t)p_t->cfg.lift_invert_cos_milli * p_t->g_counts * magnitude)))
    {
        p_t->lift_count++;
    }
    else
    {
        p_t->lift_count = 0;
    }
    if (p_t->lift_count >= p_t->cfg.lift_confirm)
    {
        p_t->lifted = true;
        return (true);
    }
    return (false);
}

void
terrain_lift_disarm (terrain_t * p_t)
{
    p_t->lift_count = 0;
    p_t->lifted     = false;
    p_t->lift_fx    = p_t->rest_ax * FILT_SCALE;
    p_t->lift_fy    = p_t->rest_ay * FILT_SCALE;
    p_t->lift_fz    = p_t->rest_az * FILT_SCALE;
}

bool
terrain_relevel (terrain_t * p_t)
{
    int32_t x_val;
    int32_t y_val;
    int32_t z_val;

    if ((!p_t->calibrated) || (p_t->done_cnt < 2) || (!p_t->done_still[0]) ||
        (!p_t->done_still[1]))
    {
        return (false);
    }
    x_val =
        (p_t->done_s[0][0] + p_t->done_s[1][0]) / (2 * TERRAIN_BLOCK_SAMPLES);
    y_val =
        (p_t->done_s[0][1] + p_t->done_s[1][1]) / (2 * TERRAIN_BLOCK_SAMPLES);
    z_val =
        (p_t->done_s[0][2] + p_t->done_s[1][2]) / (2 * TERRAIN_BLOCK_SAMPLES);
    if (z_val <= 0)
    {
        return (false); /* upside down: refuse      */
    }
    /* Cast: the sum of squares is never negative; with the car still (checked
     * above) the vector is about 1 g, far below INT32_MAX. */
    p_t->g_counts = isqrt32(
        (uint32_t)((x_val * x_val) + (y_val * y_val) + (z_val * z_val)));
    p_t->rest_ax       = x_val;
    p_t->rest_ay       = y_val;
    p_t->rest_az       = z_val;
    p_t->pitch0        = terrain_atan2_ddeg(x_val, z_val);
    p_t->roll0         = terrain_atan2_ddeg(y_val, z_val);
    p_t->fx            = x_val * FILT_SCALE;
    p_t->fy            = y_val * FILT_SCALE;
    p_t->fz            = z_val * FILT_SCALE;
    p_t->pitch         = 0;
    p_t->roll          = 0;
    p_t->sp            = 0;
    p_t->sr            = 0;
    p_t->state         = TERRAIN_MONITORING;
    p_t->armed         = false;
    p_t->confirm_cnt   = 0;
    p_t->pre_rise_q8   = 0;
    p_t->pre_len_q8    = 0;
    p_t->pre_max_pitch = 0;
    p_t->pre_max_roll  = 0;
    p_t->tilted        = false;
    terrain_lift_disarm(p_t);
    return (p_t->g_counts > 0);
}

int32_t
terrain_step (terrain_t * p_t, terrain_in_t const * p_in,
              terrain_out_evt_t p_out[4])
{
    int32_t num = 0;
    int32_t ax_val;

    /* 1. Calibration: average the first samples with the car at rest. */
    if (!p_t->calibrated)
    {
        p_t->sum_ax += p_in->ax;
        p_t->sum_ay += p_in->ay;
        p_t->sum_az += p_in->az;
        p_t->cal_n++;
        if (p_t->cal_n >= TERRAIN_CAL_SAMPLES)
        {
            int32_t x_val = p_t->sum_ax / p_t->cal_n;
            int32_t y_val = p_t->sum_ay / p_t->cal_n;
            int32_t z_val = p_t->sum_az / p_t->cal_n;

            p_t->g_counts   = isqrt32((
                uint32_t)((x_val * x_val) + (y_val * y_val) + (z_val * z_val)));
            p_t->rest_ax    = x_val;
            p_t->rest_ay    = y_val;
            p_t->rest_az    = z_val;
            p_t->pitch0     = terrain_atan2_ddeg(x_val, z_val);
            p_t->roll0      = terrain_atan2_ddeg(y_val, z_val);
            p_t->fx         = x_val * FILT_SCALE;
            p_t->fy         = y_val * FILT_SCALE;
            p_t->fz         = z_val * FILT_SCALE;
            p_t->calibrated = (p_t->g_counts > 0);
            terrain_lift_disarm(p_t);
        }
        return (0);
    }

    /* 1b. Stillness blocks for terrain_relevel(). */
    {
        int32_t v_val[3] = { p_in->ax, p_in->ay, p_in->az };
        int32_t idx;

        for (idx = 0; idx < 3; idx++)
        {
            if (0 == p_t->blk_n)
            {
                p_t->blk_s[idx]   = 0;
                p_t->blk_min[idx] = v_val[idx];
                p_t->blk_max[idx] = v_val[idx];
            }
            p_t->blk_s[idx] += v_val[idx];
            p_t->blk_min[idx] = (v_val[idx] < p_t->blk_min[idx])
                                    ? v_val[idx]
                                    : p_t->blk_min[idx];
            p_t->blk_max[idx] = (v_val[idx] > p_t->blk_max[idx])
                                    ? v_val[idx]
                                    : p_t->blk_max[idx];
        }
        p_t->blk_moved = ((0 == p_t->blk_n) ? false : p_t->blk_moved) ||
                         (p_in->ds_mm_q8 != 0);
        p_t->blk_n++;
        if (p_t->blk_n >= TERRAIN_BLOCK_SAMPLES)
        {
            bool b_still = !p_t->blk_moved;

            for (idx = 0; idx < 3; idx++)
            {
                b_still = b_still && ((p_t->blk_max[idx] - p_t->blk_min[idx]) <=
                                      TERRAIN_STILL_COUNTS);
                p_t->done_s[0][idx] = p_t->done_s[1][idx];
                p_t->done_s[1][idx] = p_t->blk_s[idx];
            }
            p_t->done_still[0] = p_t->done_still[1];
            p_t->done_still[1] = b_still;
            p_t->done_cnt      = (p_t->done_cnt < 2) ? (p_t->done_cnt + 1) : 2;
            p_t->blk_n         = 0;
        }
    }

    /* 2. Pitch/roll: remove driving acceleration, low-pass, atan2. */
    /* Cast: widening, int16_t always fits int32_t. */
    ax_val =
        (int32_t)p_in->ax - ((p_in->lin_acc_mm_s2 * p_t->g_counts) / G_MM_S2);
    p_t->fx += ((ax_val * FILT_SCALE) - p_t->fx) >> LP_SHIFT;
    /* Cast: widening, int16_t always fits int32_t. */
    p_t->fy += (((int32_t)p_in->ay * FILT_SCALE) - p_t->fy) >> LP_SHIFT;
    /* Cast: widening, int16_t always fits int32_t. */
    p_t->fz += (((int32_t)p_in->az * FILT_SCALE) - p_t->fz) >> LP_SHIFT;
    p_t->pitch = terrain_atan2_ddeg(p_t->fx, p_t->fz) - p_t->pitch0;
    p_t->roll  = terrain_atan2_ddeg(p_t->fy, p_t->fz) - p_t->roll0;
    p_t->sp += (p_t->pitch - p_t->sp) / 4; /* second stage: ~0.2 s */
    p_t->sr += (p_t->roll - p_t->sr) / 4;

    /* 3. Lift-and-invert stop; independent of hump state and wheel motion. */
    if (lift_step(p_t, p_in))
    {
        emit(p_out, &num, TERRAIN_EVT_LIFT, 0, true, false);
    }

    /* 4. Tilt alarm (edge-triggered). */
    if ((!p_t->tilted) && (iabs(p_t->roll) > p_t->cfg.tilt_ddeg))
    {
        p_t->tilted = true;
        emit(p_out, &num, TERRAIN_EVT_TILT, 0, true, false);
    }
    else if (p_t->tilted && (iabs(p_t->roll) < (p_t->cfg.tilt_ddeg / 2)))
    {
        p_t->tilted = false;
    }
    else
    {
        /* no change */
    }

    /* 5. Hump sequence and heading. */
    hump_step(p_t, p_in, p_out, &num);
    heading_step(p_t, p_in, p_out, &num);

    return (num);
}

/*** end of file ***/
