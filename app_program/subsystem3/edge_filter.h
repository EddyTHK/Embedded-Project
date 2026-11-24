/** @file edge_filter.h
 *
 * @brief Glitch filter for the barcode sensor's digital edges (pure logic,
 *        host-testable).
 *
 * 2026-10-29 car log: with the motors running, the barcode DOUT produced
 * bursts of ~300 us pulses (comparator chatter / motor noise).  They filled
 * the 64-edge buffer (62 "elements", most 0-1 mm wide) and wrecked every
 * decode.  A level change now only counts once it has held for glitch_us;
 * a change that reverses sooner is discarded as a glitch.  The committed
 * edge keeps the time/position of its FIRST transition, so bar widths are
 * not shifted by the filter delay.
 */
#ifndef EDGE_FILTER_H
#define EDGE_FILTER_H

#include <stdint.h>
#include <stdbool.h>

typedef struct
{
    int32_t  pos; /* encoder position (left + right counts) */
    uint32_t t_us;
    uint32_t level; /* raw pin level after the edge            */
} bc_edge_t;

typedef struct
{
    uint32_t  committed; /* level of the last accepted edge        */
    bool      have_cand;
    bc_edge_t cand; /* change waiting to prove it is real      */
    uint32_t  glitch_us;
    uint32_t  glitches; /* rejected changes (diagnostic)           */
} edge_filter_t;

void ef_init(edge_filter_t * p_f, uint32_t level, uint32_t glitch_us);
/** Feed one raw edge.  Returns the number of edges accepted (0 or 1) into
 * p_out. */
uint32_t ef_feed(edge_filter_t * p_f, bc_edge_t const * p_raw,
                 bc_edge_t * p_out);
/** Accept a waiting change once it has held for glitch_us.  Returns 0 or 1. */
uint32_t ef_poll(edge_filter_t * p_f, uint32_t now_us, bc_edge_t * p_out);

/*
 * Sampled barcode reader (v5).  2026-10-29 car log: the barcode DOUT
 * oscillated so fast at bar edges (>50 kHz; 21157 raw edges dropped from a
 * 256-entry ring drained every 5 ms) that the edge interrupt starved the CPU
 * and the car stalled while reading.  The pin is now SAMPLED at a bounded rate
 * by a timer callback (BC2: every requested 500 us) - CPU cost is fixed however
 * much the comparator chatters - and an up/down counter acts as a software
 * Schmitt trigger: the level only flips after k more opposite samples than same
 * samples.  The emitted edge carries the position where the counter last left
 * zero, the same rule for rising and falling edges, so element widths are
 * preserved.
 */
typedef struct
{
    uint32_t  committed; /* clean level                               */
    uint32_t  count;     /* evidence for the opposite level, 0..k     */
    uint32_t  k;
    bc_edge_t depart;  /* where the counter last left zero          */
    uint32_t  chatter; /* aborted flips (diagnostic)                */
} bc_sampler_t;

void bs_init(bc_sampler_t * p_s, uint32_t level, uint32_t kdx);
/** One pin sample.  Returns 1 and fills p_out when the clean level flips. */
uint32_t bs_sample(bc_sampler_t * p_s, uint32_t raw, int32_t pos, uint32_t t_us,
                   bc_edge_t * p_out);

#endif /* EDGE_FILTER_H */

/*** end of file ***/
