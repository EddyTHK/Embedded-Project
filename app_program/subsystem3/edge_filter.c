/** @file edge_filter.c
 *
 * @brief Barcode edge glitch filter (see edge_filter.h).
 */
#include <stddef.h>
#include "edge_filter.h"

void
ef_init (edge_filter_t * p_f, uint32_t level, uint32_t glitch_us)
{
    p_f->committed = level;
    p_f->have_cand = false;
    p_f->glitch_us = glitch_us;
    p_f->glitches  = 0U;
}

static uint32_t
commit (edge_filter_t * p_f, bc_edge_t * p_out)
{
    p_f->committed = p_f->cand.level;
    p_f->have_cand = false;
    *p_out         = p_f->cand;
    return (1U);
}

uint32_t
ef_feed (edge_filter_t * p_f, bc_edge_t const * p_raw, bc_edge_t * p_out)
{
    uint32_t num = 0U;

    if (p_f->have_cand)
    {
        if ((p_raw->t_us - p_f->cand.t_us) < p_f->glitch_us)
        {
            if (p_raw->level == p_f->committed)
            {
                p_f->have_cand = false; /* changed back: glitch  */
                p_f->glitches++;
            }
            return (0U); /* or duplicate edge     */
        }
        num = commit(p_f, p_out); /* held long enough      */
    }

    if (p_raw->level != p_f->committed)
    {
        p_f->cand      = *p_raw;
        p_f->have_cand = true;
    }
    return (num);
}

uint32_t
ef_poll (edge_filter_t * p_f, uint32_t now_us, bc_edge_t * p_out)
{
    if (p_f->have_cand && ((now_us - p_f->cand.t_us) >= p_f->glitch_us))
    {
        return (commit(p_f, p_out));
    }
    return (0U);
}

void
bs_init (bc_sampler_t * p_s, uint32_t level, uint32_t kdx)
{
    p_s->committed = (level != 0U) ? 1U : 0U;
    p_s->count     = 0U;
    p_s->k         = (0U == kdx) ? 1U : kdx;
    p_s->chatter   = 0U;
}

uint32_t
bs_sample (bc_sampler_t * p_s, uint32_t raw, int32_t pos, uint32_t t_us,
           bc_edge_t * p_out)
{
    uint32_t lvl = (raw != 0U) ? 1U : 0U;

    if (lvl != p_s->committed)
    {
        if (0U == p_s->count)
        {
            p_s->depart.pos   = pos;
            p_s->depart.t_us  = t_us;
            p_s->depart.level = lvl;
        }
        p_s->count++;
        if (p_s->count >= p_s->k)
        {
            p_s->committed = lvl;
            p_s->count     = 0U;
            *p_out         = p_s->depart;
            return (1U);
        }
    }
    else if (p_s->count > 0U)
    {
        p_s->count--;
        if (0U == p_s->count)
        {
            p_s->chatter++;
        }
    }
    else
    {
        /* steady */
    }
    return (0U);
}

/*** end of file ***/
