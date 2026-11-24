/** @file obstacle_logic.c
 *
 * @brief Buddy 5 obstacle validation, profiling and planning (see header).
 */
#include "obstacle_logic.h"
#include "car_status.h"
#include "car_config.h"

#define Q15 (32768)
/* v20.75: farther behind the box than this does not block a side */
#define CLEAR_DEPTH_CM (20)
/* v20.89: corridor in which the nearest echo is the box */
#define PATH_CM (15)
#define FACE_CM (8) /* face-angle fit: echoes this close to the nearest */
/* larger jumps split clusters (2026-11-11: 25, was 15) */
#define CONTINUITY_CM (CAR_SCAN_SAME_OBJ_CM)
#define CLEAR_OPEN    (255)
#define MM_PER_CM     (10)

static int32_t
iabs (int32_t v_val)
{
    return ((v_val < 0) ? -v_val : v_val);
}

/* sin for 0..180 degrees, Bhaskara I approximation (error < 0.2 %). */
static int32_t
sin_deg_q15 (int32_t deg)
{
    int32_t p_val;

    deg   = (deg < 0) ? 0 : ((deg > 180) ? 180 : deg);
    p_val = deg * (180 - deg);
    return ((4 * p_val * Q15) / (40500 - p_val));
}

/* sin/cos of an angle in TENTHS of a degree (0..1800), Q15, Bhaskara. */
static int32_t
sin_d10_q15 (int32_t t_val)
{
    int64_t p_val;

    t_val = (t_val < 0) ? 0 : ((t_val > 1800) ? 1800 : t_val);
    /* Cast: widening, int32_t always fits int64_t. */
    p_val = (int64_t)t_val * (1800 - t_val);
    /* Cast: the sine approximation is at most Q15 (32768), fits int32_t. */
    return (int32_t)((4 * p_val * Q15) / (4050000 - p_val));
}

static int32_t
cos_d10_q15 (int32_t t_val)
{
    return ((t_val <= 900) ? sin_d10_q15(900 - t_val)
                           : -sin_d10_q15(t_val - 900));
}

/* v20.29: lateral position (mm, + = left) of an edge whose bounding ray is
 * at @p phi10 (0.1 deg) on a face @p d0_mm straight ahead: d0 * cot(phi). */
static int32_t
edge_mm (int32_t d0_mm, int32_t phi10)
{
    int32_t s_val;

    phi10 = (phi10 < 100) ? 100 : ((phi10 > 1700) ? 1700 : phi10);
    s_val = sin_d10_q15(phi10);
    /* Cast: widening, int32_t always fits int64_t. */
    return (int32_t)(((int64_t)d0_mm * cos_d10_q15(phi10)) /
                     ((s_val < 1) ? 1 : s_val));
}

int32_t
obs_cos_q15 (int32_t deg)
{
    return ((deg <= 90) ? sin_deg_q15(90 - deg) : -sin_deg_q15(deg - 90));
}

/* v20.84: integer square root (floor). */
uint32_t
obs_isqrt (uint32_t v_val)
{
    uint32_t r_val = 0U;
    uint32_t b_val = 1UL << 30;

    while (b_val > v_val)
    {
        b_val >>= 2;
    }
    while (b_val != 0U)
    {
        if (v_val >= (r_val + b_val))
        {
            v_val -= r_val + b_val;
            r_val = (r_val >> 1) + b_val;
        }
        else
        {
            r_val >>= 1;
        }
        b_val >>= 2;
    }
    return r_val;
}

void
obs_monitor_init (obs_monitor_t * p_m, obs_cfg_t const * p_cfg)
{
    *p_m     = (obs_monitor_t){ 0 };
    p_m->cfg = *p_cfg;
}

bool
obs_monitor_step (obs_monitor_t * p_m, uint16_t dist_cm)
{
    /* Cast: widening, uint16_t always fits int32_t. */
    bool b_close = ((int32_t)dist_cm <= p_m->cfg.stop_cm);
    bool b_was   = p_m->detected;

    /* A missing echo is NOT treated as clear: it may be an absorbing
     * surface.  It only counts as "far" when the object was not close.   */
    /* 2026-10-30 run: an object at 9-12 cm came back as close / no echo /
     * close (an angled or very near surface), so the count kept resetting
     * and the car never stopped.  A missing echo now HOLDS the close count
     * (it neither confirms nor clears); only a real far reading clears it. */
    /* Cast: constant fits uint16_t. */
    if (b_close)
    {
        p_m->close_cnt++;
    }
    /* Cast: constant 511 fits uint16_t. */
    else if (dist_cm != (uint16_t)CAR_US_NO_ECHO_CM)
    {
        p_m->close_cnt = 0;
    }
    else
    {
        /* no echo: hold */
    }
    /* Cast: constant fits uint16_t. */
    p_m->far_cnt = (!b_close && (dist_cm != (uint16_t)CAR_US_NO_ECHO_CM))
                       ? (p_m->far_cnt + 1)
                       : (b_close ? 0 : p_m->far_cnt);

    if ((!p_m->detected) && (p_m->close_cnt >= p_m->cfg.confirm))
    {
        p_m->detected = true;
    }
    else if (p_m->detected && (p_m->far_cnt >= p_m->cfg.confirm))
    {
        p_m->detected = false;
    }
    else
    {
        /* hold */
    }
    if (p_m->detected != b_was)
    {
        p_m->far_cnt   = 0;
        p_m->close_cnt = 0;
    }
    return (p_m->detected != b_was);
}

void
obs_profile (obs_cfg_t const * p_cfg, obs_sample_t const * p_s, uint32_t num,
             bool b_retry_allowed, obs_profile_t * p_out)
{
    obs_sample_t s_val[OBS_MAX_SAMPLES];
    int32_t      x_val[OBS_MAX_SAMPLES];
    bool         hit[OBS_MAX_SAMPLES];
    int32_t      cl_val[OBS_MAX_SAMPLES]; /* cluster id per sample   */
    uint32_t     idx;
    uint32_t     jdx;
    int32_t      cid          = -1;
    int32_t      best         = -1;
    int32_t      best_x       = 0x7FFFFFFF;
    int32_t      half_body_cm = p_cfg->car_width_mm / (2 * MM_PER_CM);
    int32_t      need_mm      = (p_cfg->car_width_mm / 2) + p_cfg->margin_mm;
    int32_t      shift_l;
    int32_t      shift_r;
    bool         b_ok_l;
    bool         b_ok_r;

    *p_out            = (obs_profile_t){ 0 };
    p_out->action     = AVOID_CONTINUE;
    p_out->clear_l_cm = CLEAR_OPEN;
    p_out->clear_r_cm = CLEAR_OPEN;
    num               = (num > OBS_MAX_SAMPLES) ? OBS_MAX_SAMPLES : num;

    /* Sort by angle (insertion sort, n <= 48). */
    for (idx = 0U; idx < num; idx++)
    {
        obs_sample_t sample = p_s[idx];

        jdx = idx;
        while ((jdx > 0U) && (s_val[jdx - 1U].angle_deg > sample.angle_deg))
        {
            s_val[jdx] = s_val[jdx - 1U];
            jdx--;
        }
        s_val[jdx] = sample;
    }

    /* Hits, lateral position, clusters of adjacent continuous hits. */
    for (idx = 0U; idx < num; idx++)
    {
        /* Cast: widening, uint16_t always fits int32_t. */
        hit[idx] = ((int32_t)s_val[idx].dist_cm <= p_cfg->range_cm);
        /* Cast: widening, uint16_t always fits int32_t. */
        x_val[idx] =
            ((int32_t)s_val[idx].dist_cm * obs_cos_q15(s_val[idx].angle_deg)) /
            Q15;
        if (!hit[idx])
        {
            cl_val[idx] = -1;
            continue;
        }
        /* Cast: widening, uint16_t always fits int32_t. */
        if ((0U == idx) || (!hit[idx - 1U]) ||
            (iabs((int32_t)s_val[idx].dist_cm -
                  (int32_t)s_val[idx - 1U].dist_cm) > CONTINUITY_CM))
        {
            cid++;
        }
        cl_val[idx] = cid;
        /* v20.89 team 09:43 log: the 2nd scan picked an object 42-51 cm away
         * (straight ahead) over the book at 22 cm (just right of ahead),
         * because it was nearer the car's PATH.  With box-only decisions
         * the box is the NEAREST echo, as in the scan itself.            */
        /* Score: echoes inside the car's corridor (|x| <= PATH_CM) rank by
         * distance (nearest wins); others only by |x|, after all of them. */
        {
            /* Cast: widening, uint16_t always fits int32_t. */
            int32_t score =
                ((CAR_SCAN_BOX_ONLY != 0) && (iabs(x_val[idx]) <= PATH_CM))
                    ? (int32_t)s_val[idx].dist_cm
                    : (1000 + iabs(x_val[idx]));
            if (score < best_x)
            {
                best_x = score;
                best   = cid;
            }
        }
    }

    if (best < 0)
    {
        return; /* nothing in range    */
    }

    /* Extent of the cluster nearest the car's path. */
    p_out->present       = true;
    p_out->left_edge_cm  = -32768;
    p_out->right_edge_cm = 32767;
    p_out->closest_cm    = 0xFFFFU;
    /* v20.85 team 09:06 log: the right-hand echoes read 2-5 cm SHORTER
     * than a square face allows and the left ones longer - the box face
     * was 17 deg off square to the car (the car stopped at an angle).
     * Least-squares line through the box's echoes: its slope is how far
     * the car must turn to face it squarely.                          */
    {
        int64_t  sx_val = 0;
        int64_t  sy_val = 0;
        int64_t  sxx    = 0;
        int64_t  sxy    = 0;
        int32_t  m_val  = 0;
        uint16_t dmin   = 0xFFFFU;
        for (idx = 0U; idx < num; idx++)
        {
            if ((cl_val[idx] == best) && (s_val[idx].dist_cm < dmin))
            {
                dmin = s_val[idx].dist_cm;
            }
        }
        for (idx = 0U; idx < num; idx++)
        {
            /* the FACE only: echoes near the nearest one (2026-11-11: the
             * box cluster now also holds its body further back) */
            /* Cast: widening, uint16_t always fits int32_t. */
            if ((cl_val[idx] == best) &&
                ((int32_t)s_val[idx].dist_cm <= ((int32_t)dmin + FACE_CM)))
            {
                /* Cast: widening, uint16_t always fits int32_t. */
                int32_t xm_val = ((int32_t)s_val[idx].dist_cm * 10 *
                                  obs_cos_q15(s_val[idx].angle_deg)) /
                                 Q15;
                /* Casts: widening, uint16_t always fits int32_t; widening,
                 * uint8_t always fits int32_t. */
                int32_t ym_val =
                    ((int32_t)s_val[idx].dist_cm * 10 *
                     obs_cos_q15(iabs((int32_t)s_val[idx].angle_deg - 90))) /
                    Q15;
                sx_val += xm_val;
                sy_val += ym_val;
                /* Cast: widening, int32_t always fits int64_t. */
                sxx += (int64_t)xm_val * xm_val;
                /* Cast: widening, int32_t always fits int64_t. */
                sxy += (int64_t)xm_val * ym_val;
                m_val++;
            }
        }
        p_out->face_yaw_deg = 0;
        if (m_val >= 4)
        {
            int64_t vxx = (sxx * m_val) - (sx_val * sx_val);
            int64_t vxy = (sxy * m_val) - (sx_val * sy_val);
            if (vxx > 0)
            {
                /* slope b = dy/dx (x + = left).  b > 0: the left side is
                 * farther - face it by turning RIGHT by atan(b).          */
                int32_t bq_val = (int32_t)((vxy * Q15) / vxx); /* b in Q15 */
                int32_t ab_val = iabs(bq_val);
                int32_t d_val;
                int32_t best_d = 0;
                int32_t best_e = 0x7FFFFFFF;
                for (d_val = 0; d_val <= 45; d_val++)
                {
                    int32_t c_val = obs_cos_q15(d_val);
                    /* Cast: widening, int32_t always fits int64_t. */
                    int32_t tq_val =
                        (int32_t)(((int64_t)obs_cos_q15(90 - d_val) * Q15) /
                                  c_val); /* tan d */
                    int32_t e_val = iabs(tq_val - ab_val);
                    if (e_val < best_e)
                    {
                        best_e = e_val;
                        best_d = d_val;
                    }
                }
                /* Cast: best_d is 0..45 degrees, fits int16_t. */
                p_out->face_yaw_deg =
                    (int16_t)((bq_val > 0) ? -best_d : best_d);
            }
        }
    }
#if CAR_SCAN_FACE_CHECK
    /* v20.84 team 18:44: box more to the RIGHT, scan said 19 cm left /
     * 11 cm right - the left hits at 48-60 deg read 2.4-3.6 cm SHORTER
     * than the box's front face can be at those angles (22 cm / sin a):
     * the wide beam caught the face nearer the middle and the reading was
     * booked at the far angle.  For the NAVIGATION edges each hit's
     * sideways position is capped at what its RANGE allows on a face
     * square to the car at the nearest reading d0: sqrt(d^2 - d0^2).
     * A true face echo gives exactly d*cos(a); a beam-edge echo gives
     * less.  (The graded width estimate below is unchanged.)          */
    {
        uint16_t dmin   = 0xFFFFU;
        int32_t  y0_val = 0;
        int32_t  aoff   = 999;
        for (idx = 0U; idx < num; idx++)
        {
            /* Cast: widening, uint8_t always fits int32_t. */
            if ((cl_val[idx] == best) &&
                ((s_val[idx].dist_cm < dmin) ||
                 ((s_val[idx].dist_cm == dmin) &&
                  (iabs((int32_t)s_val[idx].angle_deg - 90) < aoff))))
            {
                /* Cast: widening, uint8_t always fits int32_t. */
                aoff = iabs((int32_t)s_val[idx].angle_deg - 90);
                dmin = s_val[idx].dist_cm;
                /* face depth = the nearest echo's FORWARD distance (for a
                 * box off to one side its nearest point is not ahead)   */
                /* Casts: widening, uint16_t always fits int32_t; widening,
                 * uint8_t always fits int32_t. */
                y0_val =
                    ((int32_t)s_val[idx].dist_cm *
                     obs_cos_q15(iabs((int32_t)s_val[idx].angle_deg - 90))) /
                    Q15;
            }
        }
        for (idx = 0U; idx < num; idx++)
        {
            if (cl_val[idx] == best)
            {
                /* Cast: widening, uint16_t always fits int32_t. */
                int32_t dd_val = (int32_t)s_val[idx].dist_cm;
                int32_t d0_val = (y0_val < dd_val) ? y0_val : dd_val;
                /* Casts: d0_val <= dd_val, so the difference of squares is
                 * non-negative; its square root is at most 510 cm, fits
                 * int32_t. */
                int32_t cap = (int32_t)obs_isqrt(
                    (uint32_t)((dd_val * dd_val) - (d0_val * d0_val)));
                if (iabs(x_val[idx]) > cap)
                {
                    x_val[idx] = (x_val[idx] < 0) ? -cap : cap;
                }
            }
        }
    }
#endif
    for (idx = 0U; idx < num; idx++)
    {
        if (cl_val[idx] != best)
        {
            continue;
        }
        /* Cast: x_val is at most the echo distance (|x| <= 510 cm), fits
         * int16_t. */
        p_out->left_edge_cm =
            (int16_t)((x_val[idx] > p_out->left_edge_cm) ? x_val[idx]
                                                         : p_out->left_edge_cm);
        /* Cast: x_val is at most the echo distance (|x| <= 510 cm), fits
         * int16_t. */
        p_out->right_edge_cm = (int16_t)((x_val[idx] < p_out->right_edge_cm)
                                             ? x_val[idx]
                                             : p_out->right_edge_cm);
        /* Ties (same cm) resolve to the angle nearest straight ahead. */
        /* Cast: widening, uint8_t always fits int32_t. */
        if ((s_val[idx].dist_cm < p_out->closest_cm) ||
            ((s_val[idx].dist_cm == p_out->closest_cm) &&
             (iabs((int32_t)s_val[idx].angle_deg - 90) <
              iabs((int32_t)p_out->closest_deg - 90))))
        {
            p_out->closest_cm  = s_val[idx].dist_cm;
            p_out->closest_deg = s_val[idx].angle_deg;
        }
    }
    /* v20.20: the scan samples every 5 deg, so the real edge lies anywhere
     * between the last angle that hit and the first that missed - up to
     * d * tan 5 deg (~1.8 cm at 20 cm) further out than the last hit.  A
     * simulated 30 cm box at 20 cm read 26 cm wide with a narrow beam, so
     * widen each edge by that step (+1 cm for whole-cm rounding).        */
    {
        /* Cast: widening, uint16_t always fits int32_t. */
        int32_t ext = (((int32_t)p_out->closest_cm * 9) / 100) + 1;

        /* Casts: |edge| <= 510 cm and ext <= 47 cm, so the sum fits int16_t.
         */
        p_out->left_edge_cm = (int16_t)(p_out->left_edge_cm + ext);
        /* Cast: |edge| <= 510 cm and ext <= 47 cm, so the difference fits
         * int16_t. */
        p_out->right_edge_cm = (int16_t)(p_out->right_edge_cm - ext);
    }
    {
        /* Cast: widening, int16_t always fits int32_t. */
        int32_t w_val =
            (int32_t)p_out->left_edge_cm - (int32_t)p_out->right_edge_cm;
        /* Cast: clamped to 0..255 first, so it fits uint8_t. */
        p_out->width_cm =
            (uint8_t)((w_val > 255) ? 255 : ((w_val < 0) ? 0 : w_val));
    }

    /* v20.29 width ESTIMATE.  The HC-SR04 beam is ~+-15 deg wide, so a scan
     * angle still "hits" the box while its beam edge overlaps it: the
     * outermost hit angle is a beam half-angle OUTSIDE the true edge.  So
     * each true edge lies on the ray (midway to the next miss) moved one
     * beam half-angle back towards the box, at the face distance d0
     * (closest reading).  Simulated 10-20 cm boxes at 18-22 cm: mean error
     * ~5 % with the right beam angle - the angle must be calibrated.    */
    {
        int32_t lo_val = -1;
        int32_t hi_val = -1;
        /* v20.46: may be NEGATIVE - the echoes stop INSIDE the box's real
         * edges (team's 23.5 cm box, centred at 20 cm, echoed only to
         * +-27 deg instead of +-30) - then the edges are pushed OUT.   */
        int32_t tb_val =
            (p_cfg->beam_half_deg10 != 0) ? p_cfg->beam_half_deg10 : 150;
        /* Cast: widening, uint16_t always fits int32_t. */
        int32_t d0_val = (int32_t)p_out->closest_cm * MM_PER_CM;
        int32_t sl_val;
        int32_t sr_val;
        int32_t w_val;

        for (idx = 0U; idx < num; idx++)
        {
            if (cl_val[idx] == best)
            {
                /* Cast: idx < num <= OBS_MAX_SAMPLES (48), fits int32_t. */
                lo_val = (lo_val < 0) ? (int32_t)idx : lo_val;
                /* Cast: idx < num <= OBS_MAX_SAMPLES (48), fits int32_t. */
                hi_val = (int32_t)idx;
            }
        }
        /* Cast: widening, uint8_t always fits int32_t. */
        sl_val = (lo_val > 0) ? ((int32_t)s_val[lo_val].angle_deg -
                                 (int32_t)s_val[lo_val - 1].angle_deg)
                              : 0;
        /* Cast: widening, uint8_t always fits int32_t. */
        sr_val               = (hi_val < ((int32_t)num - 1))
                                   ? ((int32_t)s_val[hi_val + 1].angle_deg -
                                      (int32_t)s_val[hi_val].angle_deg)
                                   : 0;
        p_out->est_hit_l_deg = s_val[lo_val].angle_deg;
        p_out->est_hit_r_deg = s_val[hi_val].angle_deg;
        /* Casts: samples are sorted by angle, so each step is the difference
         * of two angles in 0..180, fits uint8_t. */
        p_out->est_step_l_deg = (uint8_t)sl_val;
        /* Cast: samples are sorted by angle, so the step is 0..180, fits
         * uint8_t. */
        p_out->est_step_r_deg = (uint8_t)sr_val;
        /* Cast: widening, uint8_t always fits int32_t. */
        p_out->est_left_mm =
            (int16_t)edge_mm(d0_val, ((int32_t)s_val[lo_val].angle_deg * 10) -
                                         (sl_val * 5) + tb_val);
        /* Cast: widening, uint8_t always fits int32_t. */
        p_out->est_right_mm =
            (int16_t)edge_mm(d0_val, ((int32_t)s_val[hi_val].angle_deg * 10) +
                                         (sr_val * 5) - tb_val);
        {
            int32_t nb_val =
                (p_cfg->nav_beam_deg10 != 0) ? p_cfg->nav_beam_deg10 : tb_val;
            /* Cast: widening, uint8_t always fits int32_t. */
            p_out->nav_left_mm = (int16_t)edge_mm(
                d0_val, ((int32_t)s_val[lo_val].angle_deg * 10) - (sl_val * 5) +
                            nb_val);
            /* Cast: widening, uint8_t always fits int32_t. */
            p_out->nav_right_mm = (int16_t)edge_mm(
                d0_val, ((int32_t)s_val[hi_val].angle_deg * 10) + (sr_val * 5) -
                            nb_val);
        }
        /* Cast: widening, int16_t always fits int32_t. */
        w_val = (int32_t)p_out->est_left_mm - (int32_t)p_out->est_right_mm;
        /* Cast: clamped to >= 0; |left| and |right| are below 5 110 mm, so the
         * width fits uint16_t. */
        p_out->est_width_mm = (uint16_t)((w_val < 0) ? 0 : w_val);
    }

    /* Clearance: nearest other object beyond each edge (else open). */
    for (idx = 0U; idx < num; idx++)
    {
        int32_t gap;

        if ((!hit[idx]) || (cl_val[idx] == best))
        {
            continue;
        }
        /* v20.75 team 16:55 log: box 15 cm left / 8 cm right, but right
         * was ruled out by an echo at 50 cm (27 cm BEHIND the box, 5 cm
         * outside its right edge) and the car went the long way, left.
         * Only things roughly alongside the box block a side.          */
        /* Cast: widening, uint16_t always fits int32_t. */
        if ((int32_t)s_val[idx].dist_cm >
            ((int32_t)p_out->closest_cm + CLEAR_DEPTH_CM))
        {
            continue;
        }
        if (x_val[idx] > p_out->left_edge_cm)
        {
            gap = x_val[idx] - p_out->left_edge_cm;
            /* Cast: the minimum with clear_l_cm (at most 255) fits uint8_t,
             * and gap > 0 here. */
            p_out->clear_l_cm =
                (uint8_t)((gap < p_out->clear_l_cm) ? gap : p_out->clear_l_cm);
        }
        else if (x_val[idx] < p_out->right_edge_cm)
        {
            gap = p_out->right_edge_cm - x_val[idx];
            /* Cast: the minimum with clear_r_cm (at most 255) fits uint8_t,
             * and gap > 0 here. */
            p_out->clear_r_cm =
                (uint8_t)((gap < p_out->clear_r_cm) ? gap : p_out->clear_r_cm);
        }
        else
        {
            /* overlaps the main object laterally (behind it) */
        }
    }

    /* v20.83 team 18:37: the sensor is NOT on the car's centre line
     * (pivot 4 cm from the car's left side... see car_config).  Edges are
     * measured from the pivot, so each side of the BODY is too: going
     * left, the car's RIGHT side must clear the box's left edge; going
     * right, its LEFT side must clear the right edge.                 */
    {
        int32_t bl_val = (p_cfg->body_left_mm > 0) ? p_cfg->body_left_mm
                                                   : (p_cfg->car_width_mm / 2);
        int32_t br_val = (p_cfg->body_right_mm > 0) ? p_cfg->body_right_mm
                                                    : (p_cfg->car_width_mm / 2);
        int32_t need_l =
            bl_val + p_cfg->margin_mm; /* car's left side + margin  */
        int32_t need_r =
            br_val + p_cfg->margin_mm; /* car's right side + margin */

        /* Not in the car's swept path at all: carry on. */
        /* Cast: widening, int16_t always fits int32_t. */
        if (((int32_t)p_out->right_edge_cm * MM_PER_CM > need_l) ||
            ((int32_t)p_out->left_edge_cm * MM_PER_CM < -need_r))
        {
            p_out->action = AVOID_CONTINUE;
            return;
        }
        /* Cast: widening, int16_t always fits int32_t. */
        shift_l = ((int32_t)p_out->left_edge_cm * MM_PER_CM) + need_r; /* > 0 */
        /* Cast: widening, int16_t always fits int32_t. */
        shift_r =
            ((int32_t)p_out->right_edge_cm * MM_PER_CM) - need_l; /* < 0 */
    }
    /* Cast: result deliberately unused. */
    (void)half_body_cm;
    /* Cast: result deliberately unused. */
    (void)need_mm;
    /* Cast: widening, uint8_t always fits int32_t. */
    b_ok_l = (CLEAR_OPEN == (int32_t)p_out->clear_l_cm) ||
             (((int32_t)p_out->clear_l_cm * MM_PER_CM) >=
              (p_cfg->car_width_mm + p_cfg->margin_mm));
    /* Cast: widening, uint8_t always fits int32_t. */
    b_ok_r = (CLEAR_OPEN == (int32_t)p_out->clear_r_cm) ||
             (((int32_t)p_out->clear_r_cm * MM_PER_CM) >=
              (p_cfg->car_width_mm + p_cfg->margin_mm));
#if !defined(CAR_SCAN_BOX_ONLY)
#error "CAR_SCAN_BOX_ONLY must come from car_config.h"
#elif CAR_SCAN_BOX_ONLY
    /* v20.77 team 17:07: decide from the BOX's echoes only - other
     * objects never rule a side out (still reported as clearL/R).      */
    b_ok_l = true;
    b_ok_r = true;
#endif

    if (b_ok_l && ((!b_ok_r) || (shift_l <= -shift_r)))
    {
        p_out->action = AVOID_BYPASS_LEFT;
        /* Cast: |edge| <= 510 cm, so edge * 10 plus the car's clearance is
         * well inside int16_t. */
        p_out->shift_mm = (int16_t)shift_l;
    }
    else if (b_ok_r)
    {
        p_out->action = AVOID_BYPASS_RIGHT;
        /* Cast: |edge| <= 510 cm, so edge * 10 minus the car's clearance is
         * well inside int16_t. */
        p_out->shift_mm = (int16_t)shift_r;
    }
    else
    {
        p_out->action = b_retry_allowed ? AVOID_REVERSE_RETRY : AVOID_NO_ROUTE;
    }
#if CAR_SCAN_SQUARE_DEG > 0
    /* v20.85: box face well off square - turn to face it and scan again
     * (once: the rescan comes with retry_allowed false).               */
    if (retry_allowed && (p_cfg->square_deg > 0) &&
        ((p_out->action == AVOID_BYPASS_LEFT) ||
         (p_out->action == AVOID_BYPASS_RIGHT)) &&
        (iabs(p_out->face_yaw_deg) >= p_cfg->square_deg))
    {
        p_out->action = AVOID_SQUARE_UP;
    }
#endif
}

/* ---------------------------------------------------- packed scan result */
#define RES_CLOSEST_BITS (9U)
#define RES_WIDTH_BITS   (8U)
#define RES_YAW_BITS     (8U)
#define RES_MM_BITS      (12U)

/* Saturate @p value to an unsigned field of @p bits. */
static uint32_t
res_put_u (int32_t value, uint32_t bits)
{
    int32_t max = (int32_t)((1UL << bits) - 1UL); /* Cast: bits <= 12. */

    value = (value < 0) ? 0 : ((value > max) ? max : value);
    return ((uint32_t)value); /* Cast: value was clamped to 0..max. */
}

/* Saturate @p value to a two's complement field of @p bits. */
static uint32_t
res_put_s (int32_t value, uint32_t bits)
{
    int32_t max = (int32_t)((1UL << (bits - 1U)) - 1UL); /* Cast: bits <= 12. */
    int32_t min = -max - 1;

    value = (value < min) ? min : ((value > max) ? max : value);
    /* Cast: two's complement bit pattern, masked to the field width. */
    return ((uint32_t)value & ((1UL << bits) - 1UL));
}

void
obs_result_pack (obs_profile_t const * p_prof, uint32_t * p_words)
{
    p_words[0] = res_put_u(p_prof->closest_cm, RES_CLOSEST_BITS) |
                 (res_put_u(p_prof->width_cm, RES_WIDTH_BITS) << 9U) |
                 (res_put_s(p_prof->face_yaw_deg, RES_YAW_BITS) << 17U);
    p_words[1] = res_put_s(p_prof->shift_mm, RES_MM_BITS) |
                 (res_put_s(p_prof->nav_left_mm, RES_MM_BITS) << 12U);
    p_words[2] = res_put_s(p_prof->nav_right_mm, RES_MM_BITS) |
                 (res_put_u(p_prof->est_width_mm, RES_MM_BITS) << 12U);
}

void
obs_result_unpack (uint32_t const * p_words, obs_result_t * p_out)
{
    /* Casts: every field is masked to at most 12 bits before narrowing,
     * and signed fields are sign-extended from their width. */
    p_out->closest_cm = (uint16_t)(p_words[0] & 0x1FFUL);
    /* Cast: masked to 8 bits, fits uint8_t. */
    p_out->width_cm = (uint8_t)((p_words[0] >> 9U) & 0xFFUL);
    /* Cast: sign-extended 8-bit field (-128..127), fits int16_t. */
    p_out->face_yaw_deg = (int16_t)car_sext(p_words[0] >> 17U, RES_YAW_BITS);
    /* Cast: sign-extended 12-bit field (-2048..2047), fits int16_t. */
    p_out->shift_mm = (int16_t)car_sext(p_words[1], RES_MM_BITS);
    /* Cast: sign-extended 12-bit field (-2048..2047), fits int16_t. */
    p_out->nav_left_mm = (int16_t)car_sext(p_words[1] >> 12U, RES_MM_BITS);
    /* Cast: sign-extended 12-bit field (-2048..2047), fits int16_t. */
    p_out->nav_right_mm = (int16_t)car_sext(p_words[2], RES_MM_BITS);
    /* Cast: masked to 12 bits (0..4095), fits uint16_t. */
    p_out->est_width_mm = (uint16_t)((p_words[2] >> 12U) & 0xFFFUL);
}

/*** end of file ***/
