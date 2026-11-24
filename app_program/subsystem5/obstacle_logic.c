/** @file obstacle_logic.c
 *
 * @brief Buddy 5 obstacle validation, profiling and planning (see header).
 */
#include "obstacle_logic.h"

#define Q15             (32768)
#define CONTINUITY_CM   (15)        /* larger jumps split clusters        */
#define CLEAR_OPEN      (255)
#define MM_PER_CM       (10)

static int32_t
iabs (int32_t v)
{
    return ((v < 0) ? -v : v);
}

/* sin for 0..180 degrees, Bhaskara I approximation (error < 0.2 %). */
static int32_t
sin_deg_q15 (int32_t deg)
{
    int32_t p;

    deg = (deg < 0) ? 0 : ((deg > 180) ? 180 : deg);
    p   = deg * (180 - deg);
    return ((4 * p * Q15) / (40500 - p));
}

int32_t
obs_cos_q15 (int32_t deg)
{
    return ((deg <= 90) ? sin_deg_q15(90 - deg) : -sin_deg_q15(deg - 90));
}

void
obs_monitor_init (obs_monitor_t * p_m, obs_cfg_t const * p_cfg)
{
    *p_m = (obs_monitor_t){ 0 };
    p_m->cfg = *p_cfg;
}

bool
obs_monitor_step (obs_monitor_t * p_m, uint16_t dist_cm)
{
    bool close = ((int32_t)dist_cm <= p_m->cfg.stop_cm);
    bool was   = p_m->detected;

    /* A missing echo is NOT treated as clear: it may be an absorbing
     * surface.  It only counts as "far" when the object was not close.   */
    p_m->close_cnt = close ? (p_m->close_cnt + 1) : 0;
    p_m->far_cnt   = (!close && (dist_cm != (uint16_t)CAR_US_NO_ECHO_CM)) ?
                     (p_m->far_cnt + 1) : (close ? 0 : p_m->far_cnt);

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
    if (p_m->detected != was)
    {
        p_m->far_cnt   = 0;
        p_m->close_cnt = 0;
    }
    return (p_m->detected != was);
}

void
obs_profile (obs_cfg_t const * p_cfg, obs_sample_t const * p_s, uint32_t n,
             bool retry_allowed, obs_profile_t * p_out)
{
    obs_sample_t s[OBS_MAX_SAMPLES];
    int32_t      x[OBS_MAX_SAMPLES];
    bool         hit[OBS_MAX_SAMPLES];
    int32_t      cl[OBS_MAX_SAMPLES];        /* cluster id per sample   */
    uint32_t     i;
    uint32_t     j;
    int32_t      cid = -1;
    int32_t      best = -1;
    int32_t      best_x = 0x7FFFFFFF;
    int32_t      half_body_cm = p_cfg->car_width_mm / (2 * MM_PER_CM);
    int32_t      need_mm = (p_cfg->car_width_mm / 2) + p_cfg->margin_mm;
    int32_t      shift_l;
    int32_t      shift_r;
    bool         ok_l;
    bool         ok_r;

    *p_out = (obs_profile_t){ 0 };
    p_out->action     = AVOID_CONTINUE;
    p_out->clear_l_cm = CLEAR_OPEN;
    p_out->clear_r_cm = CLEAR_OPEN;
    n = (n > OBS_MAX_SAMPLES) ? OBS_MAX_SAMPLES : n;

    /* Sort by angle (insertion sort, n <= 48). */
    for (i = 0U; i < n; i++)
    {
        obs_sample_t v = p_s[i];

        j = i;
        while ((j > 0U) && (s[j - 1U].angle_deg > v.angle_deg))
        {
            s[j] = s[j - 1U];
            j--;
        }
        s[j] = v;
    }

    /* Hits, lateral position, clusters of adjacent continuous hits. */
    for (i = 0U; i < n; i++)
    {
        hit[i] = ((int32_t)s[i].dist_cm <= p_cfg->range_cm);
        x[i]   = ((int32_t)s[i].dist_cm * obs_cos_q15(s[i].angle_deg)) / Q15;
        if (!hit[i])
        {
            cl[i] = -1;
            continue;
        }
        if ((i == 0U) || (!hit[i - 1U]) ||
            (iabs((int32_t)s[i].dist_cm - (int32_t)s[i - 1U].dist_cm) > CONTINUITY_CM))
        {
            cid++;
        }
        cl[i] = cid;
        if (iabs(x[i]) < best_x)
        {
            best_x = iabs(x[i]);
            best   = cid;
        }
    }

    if (best < 0)
    {
        return;                                  /* nothing in range    */
    }

    /* Extent of the cluster nearest the car's path. */
    p_out->present       = true;
    p_out->left_edge_cm  = -32768;
    p_out->right_edge_cm = 32767;
    p_out->closest_cm    = 0xFFFFU;
    for (i = 0U; i < n; i++)
    {
        if (cl[i] != best)
        {
            continue;
        }
        p_out->left_edge_cm  = (int16_t)((x[i] > p_out->left_edge_cm) ? x[i] : p_out->left_edge_cm);
        p_out->right_edge_cm = (int16_t)((x[i] < p_out->right_edge_cm) ? x[i] : p_out->right_edge_cm);
        /* Ties (same cm) resolve to the angle nearest straight ahead. */
        if ((s[i].dist_cm < p_out->closest_cm) ||
            ((s[i].dist_cm == p_out->closest_cm) &&
             (iabs((int32_t)s[i].angle_deg - 90) < iabs((int32_t)p_out->closest_deg - 90))))
        {
            p_out->closest_cm  = s[i].dist_cm;
            p_out->closest_deg = s[i].angle_deg;
        }
    }
    {
        int32_t w = (int32_t)p_out->left_edge_cm - (int32_t)p_out->right_edge_cm;
        p_out->width_cm = (uint8_t)((w > 255) ? 255 : ((w < 0) ? 0 : w));
    }

    /* Clearance: nearest other object beyond each edge (else open). */
    for (i = 0U; i < n; i++)
    {
        int32_t gap;

        if ((!hit[i]) || (cl[i] == best))
        {
            continue;
        }
        if (x[i] > p_out->left_edge_cm)
        {
            gap = x[i] - p_out->left_edge_cm;
            p_out->clear_l_cm = (uint8_t)((gap < p_out->clear_l_cm) ? gap : p_out->clear_l_cm);
        }
        else if (x[i] < p_out->right_edge_cm)
        {
            gap = p_out->right_edge_cm - x[i];
            p_out->clear_r_cm = (uint8_t)((gap < p_out->clear_r_cm) ? gap : p_out->clear_r_cm);
        }
        else
        {
            /* overlaps the main object laterally (behind it) */
        }
    }

    /* Not in the car's swept path at all: carry on. */
    if (((int32_t)p_out->right_edge_cm * MM_PER_CM > need_mm) ||
        ((int32_t)p_out->left_edge_cm * MM_PER_CM < -need_mm))
    {
        p_out->action = AVOID_CONTINUE;
        return;
    }
    (void)half_body_cm;

    shift_l = ((int32_t)p_out->left_edge_cm * MM_PER_CM) + need_mm;      /* > 0 */
    shift_r = ((int32_t)p_out->right_edge_cm * MM_PER_CM) - need_mm;     /* < 0 */
    ok_l = ((int32_t)p_out->clear_l_cm == CLEAR_OPEN) ||
           (((int32_t)p_out->clear_l_cm * MM_PER_CM) >= (p_cfg->car_width_mm + p_cfg->margin_mm));
    ok_r = ((int32_t)p_out->clear_r_cm == CLEAR_OPEN) ||
           (((int32_t)p_out->clear_r_cm * MM_PER_CM) >= (p_cfg->car_width_mm + p_cfg->margin_mm));

    if (ok_l && ((!ok_r) || (shift_l <= -shift_r)))
    {
        p_out->action   = AVOID_BYPASS_LEFT;
        p_out->shift_mm = (int16_t)shift_l;
    }
    else if (ok_r)
    {
        p_out->action   = AVOID_BYPASS_RIGHT;
        p_out->shift_mm = (int16_t)shift_r;
    }
    else
    {
        p_out->action = retry_allowed ? AVOID_REVERSE_RETRY : AVOID_NO_ROUTE;
    }
}


/*** a ***/
/*** end of file ***/