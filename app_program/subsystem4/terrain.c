/** @file terrain.c
 *
 * @brief Buddy 4 terrain / motion logic (see terrain.h).
 */
#include "terrain.h"

#define DDEG_90        (900)
#define DDEG_180       (1800)
#define DDEG_360       (3600)
#define Q15            (32768)
#define Q8             (256)
#define LP_SHIFT       (2)          /* low-pass alpha = 1/4               */
#define FILT_SCALE     (16)
#define G_MM_S2        (9807)
#define STILL_RETRACT_MS (3000)
#define STILL_MM_Q8    (64)         /* < 0.25 mm per sample = not moving  */
#define MAX_EVENTS     (4)

static int32_t
iabs (int32_t v)
{
    return ((v < 0) ? -v : v);
}

static int32_t
isqrt32 (uint32_t x)
{
    uint32_t res = 0U;
    uint32_t bit = 1UL << 30U;

    while (bit > x)
    {
        bit >>= 2U;
    }
    while (bit != 0U)
    {
        if (x >= res + bit)
        {
            x  -= res + bit;
            res = (res >> 1U) + bit;
        }
        else
        {
            res >>= 1U;
        }
        bit >>= 2U;
    }
    return ((int32_t)res);
}

/* atan(r) for 0 <= r <= 1 (Q15), deci-degrees.  Approximation
 * atan(r) ~ r*(pi/4) + 0.273*r*(1-r): max error ~0.22 deg.              */
static int32_t
atan_unit_ddeg (int32_t r_q15)
{
    int64_t lin  = ((int64_t)r_q15 * 450) / Q15;                         /* (pi/4) in ddeg */
    int64_t corr = ((int64_t)r_q15 * (Q15 - r_q15) / Q15) * 156 / Q15;  /* 0.273 rad = 15.64 deg */

    return ((int32_t)(lin + corr));
}

int32_t
terrain_atan2_ddeg (int32_t y, int32_t x)
{
    int32_t ax = iabs(x);
    int32_t ay = iabs(y);
    int32_t a;

    if ((ax == 0) && (ay == 0))
    {
        return (0);
    }
    if (ax >= ay)
    {
        a = atan_unit_ddeg((int32_t)(((int64_t)ay * Q15) / ax));
    }
    else
    {
        a = DDEG_90 - atan_unit_ddeg((int32_t)(((int64_t)ax * Q15) / ay));
    }
    if (x < 0)
    {
        a = DDEG_180 - a;
    }
    return ((y < 0) ? -a : a);
}

/* sin for -900..900 ddeg via Bhaskara I approximation (error < 0.0016). */
int32_t
terrain_sin_q15 (int32_t ddeg)
{
    int32_t d  = iabs(ddeg);
    int64_t p;
    int64_t s;

    d = (d > DDEG_90) ? DDEG_90 : d;
    /* sin(x) ~ 4x(180-x) / (40500 - x(180-x)) in degrees; in ddeg the
     * constant 40500 becomes 5*1800^2/4 = 4,050,000.                       */
    p = (int64_t)d * (DDEG_180 - d);
    s = (4 * p * Q15) / (((5LL * DDEG_180 * DDEG_180) / 4) - p);
    return ((int32_t)((ddeg < 0) ? -s : s));
}

void
terrain_init (terrain_t * p_t, terrain_cfg_t const * p_cfg)
{
    *p_t = (terrain_t){ 0 };
    p_t->cfg     = *p_cfg;
    p_t->state   = TERRAIN_MONITORING;
    p_t->best_mm = (uint8_t)CAR_HUMP_INVALID_MM;
    p_t->mmin[0] = 32767;
    p_t->mmin[1] = 32767;
    p_t->mmax[0] = -32768;
    p_t->mmax[1] = -32768;
}

static void
emit (terrain_out_evt_t p_out[MAX_EVENTS], int32_t * p_n, terrain_evt_t evt,
      int32_t height_mm, bool valid, bool provisional)
{
    if (*p_n < MAX_EVENTS)
    {
        p_out[*p_n].evt         = evt;
        p_out[*p_n].height_mm   = (uint8_t)((height_mm < 0) ? 0 :
                                  ((height_mm > (int32_t)CAR_HUMP_MAX_MM) ?
                                   (int32_t)CAR_HUMP_MAX_MM : height_mm));
        p_out[*p_n].valid       = valid;
        p_out[*p_n].provisional = provisional;
        (*p_n)++;
    }
}

static void
retract (terrain_t * p_t, terrain_out_evt_t p_out[MAX_EVENTS], int32_t * p_n, uint8_t why)
{
    p_t->discard_why = why;
    emit(p_out, p_n, TERRAIN_EVT_HUMP_COMPLETE, (int32_t)CAR_HUMP_INVALID_MM, false, false);
    p_t->state       = TERRAIN_MONITORING;
    p_t->confirm_cnt = 0;
}

static bool
is_level (terrain_t const * p_t)
{
    return ((iabs(p_t->pitch) < p_t->cfg.exit_ddeg) && (iabs(p_t->roll) < p_t->cfg.exit_ddeg));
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
    terrain_cfg_t const * c = &p_t->cfg;
    int32_t tilt   = (p_t->max_pitch > -p_t->min_pitch) ? p_t->max_pitch : -p_t->min_pitch;
    int32_t h_tilt = (c->wheelbase_mm > 0) ?
                     (int32_t)(((int64_t)c->wheelbase_mm * terrain_sin_q15(tilt)) / Q15) : 0;
    int32_t h_roll = (c->track_mm > 0) ?
                     (int32_t)(((int64_t)c->track_mm * terrain_sin_q15(p_t->max_roll)) / Q15) : 0;
    int32_t h_path = p_t->peak_q8 / Q8;
    int32_t h      = h_path;
    bool    ok;

    /* One-sided hump (clear roll): use the roll estimate, not the pitch
     * one.  2026-10-29 course runs over a 10 mm right-side hump: roll gave
     * 8-9 mm, consistent with the geometry (roll = asin(h / track)), but
     * pitch peaked at -7.8..-10.2 deg where the geometry allows ~3 deg,
     * so the pitch estimate read 12-13 mm.                             */
    if (p_t->max_roll >= TERRAIN_ONE_SIDE_DDEG)
    {
        h  = (h_roll > h) ? h_roll : h;
    }
    else
    {
        h  = (h_tilt > h) ? h_tilt : h;
    }
    ok = p_t->calibrated && (h >= c->min_rise_mm);
    p_t->h_path_mm = h_path;
    p_t->h_tilt_mm = h_tilt;
    p_t->h_roll_mm = h_roll;

    if (ok && ((p_t->best_mm == (uint8_t)CAR_HUMP_INVALID_MM) ||
               (h > (int32_t)p_t->best_mm)))
    {
        p_t->best_mm = (uint8_t)((h > (int32_t)CAR_HUMP_MAX_MM) ?
                                 (int32_t)CAR_HUMP_MAX_MM : h);
    }
    p_t->discard_why = ok ? TERRAIN_DISCARD_NONE : TERRAIN_DISCARD_TOO_SMALL;
    emit(p_out, p_n, TERRAIN_EVT_HUMP_COMPLETE,
         ok ? h : (int32_t)CAR_HUMP_INVALID_MM, ok, false);
    p_t->state       = TERRAIN_MONITORING;
    p_t->confirm_cnt = 0;
}

static void
hump_step (terrain_t * p_t, terrain_in_t const * p_in,
           terrain_out_evt_t p_out[MAX_EVENTS], int32_t * p_n)
{
    terrain_cfg_t const * c = &p_t->cfg;
    int32_t ds = p_in->ds_mm_q8;
    bool    tilt_in;

    if (p_t->state == TERRAIN_MONITORING)
    {
        /* Only arm after level ground: resuming mid-slope (e.g. after a
         * retraction) must not start a partial "hump" measurement.        */
        if (!p_t->armed)
        {
            p_t->confirm_cnt = is_level(p_t) ? (p_t->confirm_cnt + 1) : 0;
            if (p_t->confirm_cnt >= c->confirm)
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
        if ((p_t->pitch > c->exit_ddeg) || (iabs(p_t->roll) > c->exit_ddeg))
        {
            p_t->pre_rise_q8 += (p_t->pitch > 0) ?
                                (int32_t)(((int64_t)ds * terrain_sin_q15(p_t->pitch)) / Q15) : 0;
            p_t->pre_len_q8  += iabs(ds);
            p_t->pre_max_pitch = (p_t->sp > p_t->pre_max_pitch) ? p_t->sp : p_t->pre_max_pitch;
            p_t->pre_max_roll  = (iabs(p_t->sr) > p_t->pre_max_roll) ? iabs(p_t->sr) :
                                 p_t->pre_max_roll;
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
        tilt_in = (p_t->pitch > c->enter_ddeg) || (iabs(p_t->roll) > c->enter_ddeg) ||
                  ((p_t->pitch < -c->enter_ddeg) && (iabs(p_t->roll) > c->exit_ddeg));
        if (tilt_in && (ds > 0))
        {
            p_t->confirm_cnt++;
        }
        else if ((!tilt_in) || (ds < 0))
        {
            p_t->confirm_cnt = 0;
        }
        else
        {
            /* stationary on the slope: hold */
        }
        if (p_t->confirm_cnt >= c->confirm)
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
            p_t->max_pitch   = (p_t->pre_max_pitch > p_t->sp) ? p_t->pre_max_pitch : p_t->sp;
            p_t->min_pitch   = 0;
            p_t->max_roll    = (p_t->pre_max_roll > iabs(p_t->sr)) ? p_t->pre_max_roll :
                               iabs(p_t->sr);
            emit(p_out, p_n, TERRAIN_EVT_HUMP_ASCENT, 0, false, true);
        }
        return;
    }

    /* Inside a hump: integrate rise along the travelled path. */
    p_t->rise_q8 += (int32_t)(((int64_t)ds * terrain_sin_q15(p_t->pitch)) / Q15);
    p_t->len_q8  += iabs(ds);
    p_t->peak_q8  = (p_t->rise_q8 > p_t->peak_q8) ? p_t->rise_q8 : p_t->peak_q8;
    p_t->still_ms = (iabs(ds) < STILL_MM_Q8) ? (p_t->still_ms + p_in->dt_ms) : 0;

    p_t->back_q8 += (ds < 0) ? -ds : 0;
    /* Extremes from the slower-filtered angles: a jolt on the hump must
     * not set the peak (2026-10-29: roll peaked 8.1 deg on a 10 mm hump
     * that can only lean the car ~5 deg).                                */
    p_t->max_pitch = (p_t->sp > p_t->max_pitch) ? p_t->sp : p_t->max_pitch;
    p_t->min_pitch = (p_t->sp < p_t->min_pitch) ? p_t->sp : p_t->min_pitch;
    p_t->max_roll  = (iabs(p_t->sr) > p_t->max_roll) ? iabs(p_t->sr) : p_t->max_roll;
    if (p_t->len_q8 > (c->max_len_mm * Q8))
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
        retract(p_t, p_out, p_n, TERRAIN_DISCARD_REVERSED);   /* small roll-backs allowed */
        return;
    }

    switch (p_t->state)
    {
        case TERRAIN_HUMP_ASCENT:
            if (p_t->pitch < c->exit_ddeg)
            {
                p_t->state = TERRAIN_HUMP_PEAK;
                emit(p_out, p_n, TERRAIN_EVT_HUMP_PEAK, p_t->peak_q8 / Q8, true, true);
            }
            break;

        case TERRAIN_HUMP_PEAK:
            if (p_t->pitch < -c->enter_ddeg)
            {
                p_t->state = TERRAIN_HUMP_DESCENT;
            }
            else if (p_t->pitch > c->enter_ddeg)
            {
                p_t->state = TERRAIN_HUMP_ASCENT;   /* second rise: keep going */
            }
            else
            {
                /* Level again without a nose-down phase: a bump under one
                 * side, or a plateau at the top.  Finish the same way.   */
                p_t->confirm_cnt = is_level(p_t) ? (p_t->confirm_cnt + 1) : 0;
                if (p_t->confirm_cnt >= c->confirm)
                {
                    finish(p_t, p_out, p_n);
                }
            }
            break;

        case TERRAIN_HUMP_DESCENT:
        default:
            p_t->confirm_cnt = is_level(p_t) ? (p_t->confirm_cnt + 1) : 0;
            if (p_t->confirm_cnt >= c->confirm)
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
    int32_t cx;
    int32_t cy;
    int32_t h;
    int32_t dh;

    if (!p_in->mag_ok)
    {
        return;
    }
    /* 2026-10-29 car log: raw magnetometer noise made the heading jitter
     * +/-10 deg on a straight line, so "turning" fired constantly.  The
     * field is now low-passed before atan2.                               */
    if (!p_t->mag_init)
    {
        p_t->fmx = (int32_t)p_in->mx * FILT_SCALE;
        p_t->fmy = (int32_t)p_in->my * FILT_SCALE;
        p_t->mag_init = true;
    }
    p_t->fmx += (((int32_t)p_in->mx * FILT_SCALE) - p_t->fmx) >> LP_SHIFT;
    p_t->fmy += (((int32_t)p_in->my * FILT_SCALE) - p_t->fmy) >> LP_SHIFT;
    {
        /* Running hard-iron calibration on the filtered field (improves
         * as the car turns; noise no longer widens the span).          */
        int16_t mx = (int16_t)(p_t->fmx / FILT_SCALE);
        int16_t my = (int16_t)(p_t->fmy / FILT_SCALE);

        p_t->mmin[0] = (mx < p_t->mmin[0]) ? mx : p_t->mmin[0];
        p_t->mmax[0] = (mx > p_t->mmax[0]) ? mx : p_t->mmax[0];
        p_t->mmin[1] = (my < p_t->mmin[1]) ? my : p_t->mmin[1];
        p_t->mmax[1] = (my > p_t->mmax[1]) ? my : p_t->mmax[1];
    }
    cx = (p_t->fmx / FILT_SCALE) - (((int32_t)p_t->mmin[0] + p_t->mmax[0]) / 2);
    cy = (p_t->fmy / FILT_SCALE) - (((int32_t)p_t->mmin[1] + p_t->mmax[1]) / 2);

    h = terrain_atan2_ddeg(cy, cx);
    h = (h < 0) ? (h + DDEG_360) : h;
    /* Turn rate = heading change over the last 0.5 s (not per sample:
     * differentiating single samples amplified compass noise into false
     * "turning" on the car), then low-passed.                            */
    {
        int32_t slot = p_t->hist_n % TERRAIN_RATE_WINDOW;
        int32_t win_ms;
        int32_t rate = 0;

        if (p_t->hist_n >= TERRAIN_RATE_WINDOW)
        {
            dh = h - p_t->hist[slot];
            dh = (dh > DDEG_180) ? (dh - DDEG_360) : ((dh < -DDEG_180) ? (dh + DDEG_360) : dh);
            win_ms = TERRAIN_RATE_WINDOW * ((p_in->dt_ms > 0) ? p_in->dt_ms : 1);
            rate = (dh * 100) / win_ms;                      /* deg/s */
        }
        p_t->hist[slot] = (int16_t)h;
        p_t->hist_n = (p_t->hist_n < (2 * TERRAIN_RATE_WINDOW)) ? (p_t->hist_n + 1) :
                      (TERRAIN_RATE_WINDOW + ((p_t->hist_n + 1) % TERRAIN_RATE_WINDOW));
        p_t->turn_rate_dps += (rate - p_t->turn_rate_dps) / 4;
    }
    p_t->heading_ddeg = h;

    /* An uncalibrated compass gives a meaningless heading: no TURNING. */
    if ((!p_t->turning) && terrain_compass_ready(p_t) &&
        (iabs(p_t->turn_rate_dps) > p_t->cfg.turn_rate_dps))
    {
        p_t->turning = true;
        emit(p_out, p_n, TERRAIN_EVT_TURNING, 0, true, false);
    }
    else if (p_t->turning && (iabs(p_t->turn_rate_dps) < (p_t->cfg.turn_rate_dps / 2)))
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
    return ((((int32_t)p_t->mmax[0] - p_t->mmin[0]) >= p_t->cfg.mag_span) &&
            (((int32_t)p_t->mmax[1] - p_t->mmin[1]) >= p_t->cfg.mag_span));
}

bool
terrain_relevel (terrain_t * p_t)
{
    int32_t x, y, z;

    if ((!p_t->calibrated) || (p_t->done_cnt < 2) || (!p_t->done_still[0]) || (!p_t->done_still[1]))
    {
        return (false);
    }
    x = (p_t->done_s[0][0] + p_t->done_s[1][0]) / (2 * TERRAIN_BLOCK_SAMPLES);
    y = (p_t->done_s[0][1] + p_t->done_s[1][1]) / (2 * TERRAIN_BLOCK_SAMPLES);
    z = (p_t->done_s[0][2] + p_t->done_s[1][2]) / (2 * TERRAIN_BLOCK_SAMPLES);
    if (z <= 0)
    {
        return (false);                      /* upside down: refuse      */
    }
    p_t->g_counts = isqrt32((uint32_t)((x * x) + (y * y) + (z * z)));
    p_t->pitch0   = terrain_atan2_ddeg(x, z);
    p_t->roll0    = terrain_atan2_ddeg(y, z);
    p_t->fx = x * FILT_SCALE;
    p_t->fy = y * FILT_SCALE;
    p_t->fz = z * FILT_SCALE;
    p_t->pitch = 0;
    p_t->roll  = 0;
    p_t->sp    = 0;
    p_t->sr    = 0;
    p_t->state = TERRAIN_MONITORING;
    p_t->armed = false;
    p_t->confirm_cnt   = 0;
    p_t->pre_rise_q8   = 0;
    p_t->pre_len_q8    = 0;
    p_t->pre_max_pitch = 0;
    p_t->pre_max_roll  = 0;
    p_t->tilted = false;
    return (p_t->g_counts > 0);
}

int32_t
terrain_step (terrain_t * p_t, terrain_in_t const * p_in, terrain_out_evt_t p_out[4])
{
    int32_t n = 0;
    int32_t ax;
    int32_t mag;
    int32_t dev_mg;

    /* 1. Calibration: average the first samples with the car at rest. */
    if (!p_t->calibrated)
    {
        p_t->sum_ax += p_in->ax;
        p_t->sum_ay += p_in->ay;
        p_t->sum_az += p_in->az;
        p_t->cal_n++;
        if (p_t->cal_n >= TERRAIN_CAL_SAMPLES)
        {
            int32_t x = p_t->sum_ax / p_t->cal_n;
            int32_t y = p_t->sum_ay / p_t->cal_n;
            int32_t z = p_t->sum_az / p_t->cal_n;

            p_t->g_counts   = isqrt32((uint32_t)((x * x) + (y * y) + (z * z)));
            p_t->pitch0     = terrain_atan2_ddeg(x, z);
            p_t->roll0      = terrain_atan2_ddeg(y, z);
            p_t->fx = x * FILT_SCALE;
            p_t->fy = y * FILT_SCALE;
            p_t->fz = z * FILT_SCALE;
            p_t->calibrated = (p_t->g_counts > 0);
        }
        return (0);
    }

    /* 1b. Stillness blocks for terrain_relevel(). */
    {
        int32_t v[3] = { p_in->ax, p_in->ay, p_in->az };
        int32_t i;

        for (i = 0; i < 3; i++)
        {
            if (p_t->blk_n == 0)
            {
                p_t->blk_s[i] = 0;
                p_t->blk_min[i] = v[i];
                p_t->blk_max[i] = v[i];
            }
            p_t->blk_s[i] += v[i];
            p_t->blk_min[i] = (v[i] < p_t->blk_min[i]) ? v[i] : p_t->blk_min[i];
            p_t->blk_max[i] = (v[i] > p_t->blk_max[i]) ? v[i] : p_t->blk_max[i];
        }
        p_t->blk_moved = ((p_t->blk_n == 0) ? false : p_t->blk_moved) || (p_in->ds_mm_q8 != 0);
        p_t->blk_n++;
        if (p_t->blk_n >= TERRAIN_BLOCK_SAMPLES)
        {
            bool still = !p_t->blk_moved;

            for (i = 0; i < 3; i++)
            {
                still = still && ((p_t->blk_max[i] - p_t->blk_min[i]) <= TERRAIN_STILL_COUNTS);
                p_t->done_s[0][i] = p_t->done_s[1][i];
                p_t->done_s[1][i] = p_t->blk_s[i];
            }
            p_t->done_still[0] = p_t->done_still[1];
            p_t->done_still[1] = still;
            p_t->done_cnt = (p_t->done_cnt < 2) ? (p_t->done_cnt + 1) : 2;
            p_t->blk_n = 0;
        }
    }

    /* 2. Impact: deviation of |a| from 1 g (unfiltered).  Not while a
     * hump is being crossed: a wheel dropping off the hump jolts the car
     * (2026-10-29 run: "collision / impact" right after "hump: climbing"),
     * and the ultrasonic sensor still guards against real obstacles.     */
    mag    = isqrt32((uint32_t)(((int32_t)p_in->ax * p_in->ax) +
                                ((int32_t)p_in->ay * p_in->ay) +
                                ((int32_t)p_in->az * p_in->az)));
    dev_mg = (iabs(mag - p_t->g_counts) * 1000) / p_t->g_counts;
    if ((dev_mg > p_t->cfg.impact_mg) && (p_t->state == TERRAIN_MONITORING))
    {
        p_t->last_dev_mg = dev_mg;
        emit(p_out, &n, TERRAIN_EVT_IMPACT, 0, true, false);
    }

    /* 3. Pitch/roll: remove driving acceleration, low-pass, atan2. */
    ax = (int32_t)p_in->ax - ((p_in->lin_acc_mm_s2 * p_t->g_counts) / G_MM_S2);
    p_t->fx += ((ax * FILT_SCALE) - p_t->fx) >> LP_SHIFT;
    p_t->fy += (((int32_t)p_in->ay * FILT_SCALE) - p_t->fy) >> LP_SHIFT;
    p_t->fz += (((int32_t)p_in->az * FILT_SCALE) - p_t->fz) >> LP_SHIFT;
    p_t->pitch = terrain_atan2_ddeg(p_t->fx, p_t->fz) - p_t->pitch0;
    p_t->roll  = terrain_atan2_ddeg(p_t->fy, p_t->fz) - p_t->roll0;
    p_t->sp   += (p_t->pitch - p_t->sp) / 4;   /* second stage: ~0.2 s */
    p_t->sr   += (p_t->roll - p_t->sr) / 4;

    /* 4. Tilt alarm (edge-triggered). */
    if ((!p_t->tilted) && (iabs(p_t->roll) > p_t->cfg.tilt_ddeg))
    {
        p_t->tilted = true;
        emit(p_out, &n, TERRAIN_EVT_TILT, 0, true, false);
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
    hump_step(p_t, p_in, p_out, &n);
    heading_step(p_t, p_in, p_out, &n);

    return (n);
}

/*** end of file ***/