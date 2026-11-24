/** @file code39.c
 *
 * @brief Code 39 decoder (see code39.h).
 */
#include <stddef.h>
#include "code39.h"

#define SYMBOL_STRIDE    (10U) /* 9 elements + inter-character gap */
#define WIDE_PER_SYMBOL  (3U)
#define MIN_RATIO_X10    (15U) /* narrowest wide >= 1.5 x widest narrow */
#define AGREED_RATIO_X10 (14U) /* borderline only if both rankings agree */
/* allow a compressed bar only inside a full frame */
#define PAYLOAD_BAR_RATIO_X10 (13U)
/* median narrow space; includes measured gap bias */
#define GAP_RATIO_X10 (35U)
/* allowance when the comparator shrinks white spaces */
#define GAP_BAR_RATIO (2U)
#define NONE_INDEX    (63U)

static const char g_chars[CODE39_SYMBOL_COUNT + 1U] =
    "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ-. $/+%";

/* 9-bit patterns, MSB = first element (bar), 1 = wide.  Index = character
 * position in g_chars; the start/stop '*' is handled separately.         */
static const uint16_t g_patterns[CODE39_SYMBOL_COUNT] = {
    0x034, 0x121, 0x061, 0x160, 0x031, 0x130, 0x070, 0x025, 0x124, 0x064, 0x109,
    0x049, 0x148, 0x019, 0x118, 0x058, 0x00D, 0x10C, 0x04C, 0x01C, 0x103, 0x043,
    0x142, 0x013, 0x112, 0x052, 0x007, 0x106, 0x046, 0x016, 0x181, 0x0C1, 0x1C0,
    0x091, 0x190, 0x0D0, 0x085, 0x184, 0x0C4, 0x0A8, 0x0A2, 0x08A, 0x02A
};
#define PATTERN_STAR (0x094U)

uint8_t
code39_index (char c_val)
{
    uint8_t idx;

    for (idx = 0U; idx < CODE39_SYMBOL_COUNT; idx++)
    {
        if (g_chars[idx] == c_val)
        {
            return (idx);
        }
    }
    return (NONE_INDEX);
}

char
code39_char (uint8_t index)
{
    return ((index < CODE39_SYMBOL_COUNT) ? g_chars[index] : '?');
}

/* Classify one 9-element symbol; returns 0xFFFF if not cleanly 3-wide. */
static uint16_t
classify (uint32_t const * p_w, bool b_reversed, uint32_t base, uint32_t count,
          bool b_payload)
{
    uint32_t w_val[CODE39_ELEMENTS_PER_SYMBOL];
    uint32_t idx;
    uint32_t jdx;
    uint32_t wide_min                            = 0xFFFFFFFFUL;
    uint32_t narrow_max                          = 0U;
    uint16_t pattern                             = 0U;
    uint8_t  is_wide[CODE39_ELEMENTS_PER_SYMBOL] = { 0U };

    for (idx = 0U; idx < CODE39_ELEMENTS_PER_SYMBOL; idx++)
    {
        uint32_t kdx = base + idx;
        w_val[idx]   = b_reversed ? p_w[count - 1U - kdx] : p_w[kdx];
        if (0U == w_val[idx])
        {
            return (0xFFFFU); /* missing encoder resolution / edge */
        }
    }

    /* Pick the 3 widest (stable: earlier wins ties). */
    for (jdx = 0U; jdx < WIDE_PER_SYMBOL; jdx++)
    {
        uint32_t best = CODE39_ELEMENTS_PER_SYMBOL;

        for (idx = 0U; idx < CODE39_ELEMENTS_PER_SYMBOL; idx++)
        {
            if ((0U == is_wide[idx]) && ((CODE39_ELEMENTS_PER_SYMBOL == best) ||
                                         (w_val[idx] > w_val[best])))
            {
                best = idx;
            }
        }
        is_wide[best] = 1U;
    }

    for (idx = 0U; idx < CODE39_ELEMENTS_PER_SYMBOL; idx++)
    {
        /* Cast: 9 elements of 1 bit each build a 9-bit pattern, fits uint16_t.
         */
        pattern = (uint16_t)((pattern << 1U) | is_wide[idx]);
        if (is_wide[idx] != 0U)
        {
            wide_min = (w_val[idx] < wide_min) ? w_val[idx] : wide_min;
        }
        else
        {
            narrow_max = (w_val[idx] > narrow_max) ? w_val[idx] : narrow_max;
        }
    }

    /* Reject ambiguous symbols (blur, skew, missed edge). */
    if ((wide_min * 10U) < (narrow_max * MIN_RATIO_X10))
    {
        /* The comparator can lengthen black bars and shorten white spaces.
         * Alphanumeric symbols and '*' have two wide bars and one wide
         * space. Compare each colour with itself before rejecting them. */
        uint32_t colour;
        uint16_t global_pattern   = pattern;
        bool     b_full_margin    = true;
        bool     b_compressed_bar = false;
        for (idx = 0U; idx < CODE39_ELEMENTS_PER_SYMBOL; idx++)
        {
            is_wide[idx] = 0U;
        }
        for (colour = 0U; colour < 2U; colour++)
        {
            uint32_t required = (0U == colour) ? 2U : 1U;
            wide_min          = 0xFFFFFFFFUL;
            narrow_max        = 0U;
            for (jdx = 0U; jdx < required; jdx++)
            {
                uint32_t best = CODE39_ELEMENTS_PER_SYMBOL;
                for (idx = colour; idx < CODE39_ELEMENTS_PER_SYMBOL; idx += 2U)
                {
                    if ((0U == is_wide[idx]) &&
                        ((CODE39_ELEMENTS_PER_SYMBOL == best) ||
                         (w_val[idx] > w_val[best])))
                    {
                        best = idx;
                    }
                }
                is_wide[best] = 1U;
            }
            for (idx = colour; idx < CODE39_ELEMENTS_PER_SYMBOL; idx += 2U)
            {
                if (is_wide[idx] != 0U)
                {
                    wide_min = (w_val[idx] < wide_min) ? w_val[idx] : wide_min;
                }
                else
                {
                    narrow_max =
                        (w_val[idx] > narrow_max) ? w_val[idx] : narrow_max;
                }
            }
            if ((wide_min * 10U) < (narrow_max * MIN_RATIO_X10))
            {
                b_full_margin = false;
                if ((wide_min * 10U) < (narrow_max * AGREED_RATIO_X10))
                {
                    /* Cast: widening, uint32_t always fits uint64_t. */
                    if (!b_payload || (colour != 0U) ||
                        ((uint64_t)wide_min * 10U <
                         (uint64_t)narrow_max * PAYLOAD_BAR_RATIO_X10))
                    {
                        return (0xFFFFU);
                    }
                    b_compressed_bar = true;
                }
                if ((1U == colour) && b_compressed_bar)
                {
                    return (0xFFFFU);
                }
            }
        }
        pattern = 0U;
        for (idx = 0U; idx < CODE39_ELEMENTS_PER_SYMBOL; idx++)
        {
            /* Cast: 9 elements of 1 bit each build a 9-bit pattern, fits
             * uint16_t. */
            pattern = (uint16_t)((pattern << 1U) | is_wide[idx]);
        }
        /* Recorded Z/F have 1.42--1.49 separation with unchanged ranking.
         * Allow that margin only if global and per-colour classifications
         * independently identify the same three wide elements. Complete
         * start and stop symbols are still checked by decode_direction. */
        if (!b_full_margin && (pattern != global_pattern))
        {
            return (0xFFFFU);
        }
    }
    return (pattern);
}

static uint32_t
median_narrow (uint32_t const * p_w, bool b_reversed, uint32_t base,
               uint32_t count, uint16_t pattern, uint32_t colour)
{
    uint32_t narrow[5];
    uint32_t num = 0U;
    uint32_t idx;

    for (idx = colour; idx < CODE39_ELEMENTS_PER_SYMBOL; idx += 2U)
    {
        if (0U == (pattern & (1U << (8U - idx))))
        {
            uint32_t index = base + idx;
            uint32_t width = p_w[b_reversed ? count - 1U - index : index];
            uint32_t jdx   = num;

            while ((jdx > 0U) && (narrow[jdx - 1U] > width))
            {
                narrow[jdx] = narrow[jdx - 1U];
                jdx--;
            }
            narrow[jdx] = width;
            num++;
        }
    }
    return ((num != 0U) ? narrow[num / 2U] : 0U);
}

/* A median ignores one distorted element. Allow the narrow-bar reference
 * as well when the optical comparator severely compresses white widths. */
static bool
gap_fits (uint32_t const * p_w, bool b_reversed, uint32_t base, uint32_t count,
          uint16_t pattern)
{
    uint32_t index = base + CODE39_ELEMENTS_PER_SYMBOL;
    uint32_t gap   = p_w[b_reversed ? count - 1U - index : index];

    /* Cast: widening, uint32_t always fits uint64_t. */
    return (
        (gap != 0U) &&
        (((uint64_t)gap * 10U <=
          (uint64_t)median_narrow(p_w, b_reversed, base, count, pattern, 1U) *
              GAP_RATIO_X10) ||
         ((uint64_t)gap <=
          (uint64_t)median_narrow(p_w, b_reversed, base, count, pattern, 0U) *
              GAP_BAR_RATIO)));
}

static bool
decode_direction (uint32_t const * p_w, uint32_t count, bool b_reversed,
                  code39_result_t * p_out)
{
    uint32_t n_sym = (count + 1U) / SYMBOL_STRIDE;
    uint32_t s_val;

    if ((n_sym < 3U) || ((n_sym - 2U) > CODE39_MAX_DATA))
    {
        return (false);
    }

    p_out->length   = 0U;
    p_out->reversed = b_reversed;

    for (s_val = 0U; s_val < n_sym; s_val++)
    {
        uint16_t pat = classify(p_w, b_reversed, s_val * SYMBOL_STRIDE, count,
                                (3U == n_sym) && (1U == s_val));
        uint8_t  idx;
        bool     b_found = false;

        if (((s_val + 1U) < n_sym) &&
            ((0xFFFFU == pat) ||
             !gap_fits(p_w, b_reversed, s_val * SYMBOL_STRIDE, count, pat)))
        {
            return (false);
        }
        if ((0U == s_val) || (s_val == (n_sym - 1U)))
        {
            if (pat != PATTERN_STAR)
            {
                return (false);
            }
            continue;
        }

        for (idx = 0U; idx < CODE39_SYMBOL_COUNT; idx++)
        {
            if (g_patterns[idx] == pat)
            {
                p_out->data[p_out->length] = g_chars[idx];
                p_out->length++;
                b_found = true;
                break;
            }
        }
        if (!b_found)
        {
            return (false);
        }
    }

    p_out->data[p_out->length] = '\0';
    return (true);
}

/* Estimate the scale without choosing a payload letter. Start/stop marker
 * candidates provide a local narrow-width estimate even with large leading
 * noise. The median is a fallback when chatter obscures every marker.
 * The physical threshold stays an upper bound, never a minimum bar size. */
uint32_t
code39_glitch_limit (uint32_t const * p_widths, uint32_t count,
                     uint32_t max_width)
{
    uint32_t sorted[CODE39_SCAN_MAX_ELEMENTS];
    uint32_t idx;
    uint32_t limit;
    uint32_t marker_limit = 0U;
    if ((NULL == p_widths) || (count < 29U) ||
        (count > CODE39_SCAN_MAX_ELEMENTS) || (0U == max_width))
    {
        return (0U);
    }
    for (idx = 0U; idx < count; idx++)
    {
        uint32_t jdx   = idx;
        uint32_t value = p_widths[idx];
        if (0U == value)
        {
            return (0U);
        }
        while ((jdx > 0U) && (sorted[jdx - 1U] > value))
        {
            sorted[jdx] = sorted[jdx - 1U];
            jdx--;
        }
        sorted[jdx] = value;
    }
    limit = sorted[count / 2U] / 2U;
    for (idx = 0U; idx <= count - 9U; idx++)
    {
        uint16_t pattern = classify(&p_widths[idx], false, 0U, 9U, false);
        if ((PATTERN_STAR == pattern) || (0x052U == pattern)) /* reverse '*' */
        {
            uint32_t narrow[6];
            uint32_t narrow_min[2] = { 0xFFFFFFFFUL, 0xFFFFFFFFUL };
            uint32_t narrow_max[2] = { 0U, 0U };
            uint32_t wide_max[2]   = { 0U, 0U };
            uint32_t num           = 0U;
            uint32_t kdx;
            for (kdx = 0U; kdx < 9U; kdx++)
            {
                if (0U == (pattern & (1U << (8U - kdx))))
                {
                    uint32_t jdx    = num;
                    uint32_t value  = p_widths[idx + kdx];
                    uint32_t colour = kdx & 1U;
                    if (value < narrow_min[colour])
                    {
                        narrow_min[colour] = value;
                    }
                    if (value > narrow_max[colour])
                    {
                        narrow_max[colour] = value;
                    }
                    while ((jdx > 0U) && (narrow[jdx - 1U] > value))
                    {
                        narrow[jdx] = narrow[jdx - 1U];
                        jdx--;
                    }
                    narrow[jdx] = value;
                    num++;
                }
                else if (p_widths[idx + kdx] > wide_max[kdx & 1U])
                {
                    wide_max[kdx & 1U] = p_widths[idx + kdx];
                }
                else
                {
                    /* Nothing else to do. */
                }
            }
            /* A chance marker made of tiny chatter and full-size strips is
             * not a reliable size reference. These bounds qualify only the
             * scale estimate; they do not tighten the existing decoder. */
            /* Cast: widening, uint32_t always fits uint64_t. */
            if (((uint64_t)narrow_max[0] > (uint64_t)narrow_min[0] * 2U) ||
                ((uint64_t)narrow_max[1] > (uint64_t)narrow_min[1] * 2U) ||
                ((uint64_t)wide_max[0] > (uint64_t)narrow_max[0] * 5U) ||
                ((uint64_t)wide_max[1] > (uint64_t)narrow_max[1] * 5U))
            {
                continue;
            }
            /* Lower median protects the shorter colour's narrow elements.
             * A tiny spurious marker must not override a stronger candidate. */
            uint32_t candidate = narrow[2] / 2U;
            if (candidate > marker_limit)
            {
                marker_limit = candidate;
            }
        }
    }
    if ((marker_limit != 0U) && (marker_limit < limit))
    {
        limit = marker_limit;
    }
    return ((limit < max_width) ? limit : max_width);
}

bool
code39_decode_scan (uint32_t * p_widths, uint32_t count, uint32_t min_width,
                    code39_result_t * p_out, uint32_t * p_used)
{
    uint32_t num = count;
    uint32_t idx;
    uint32_t lead;
    uint32_t trail;

    if ((NULL == p_widths) || (NULL == p_out))
    {
        return (false);
    }

    /* Never run a clean small barcode through a physical-size merge rule. */
    if ((29U == count) && code39_find_letter(p_widths, count, p_out, NULL))
    {
        if (p_used != NULL)
        {
            *p_used = 29U;
        }
        return (true);
    }
    min_width = code39_glitch_limit(p_widths, count, min_width);

    /* Merge chatter: a too-narrow element plus its right neighbour fold
     * into the element before it (bar|glitch-space|bar -> one bar).      */
    idx = 0U;
    while ((min_width > 0U) && (idx < num))
    {
        if (p_widths[idx] >= min_width)
        {
            idx++;
        }
        else if ((0U == idx) || ((idx + 1U) >= num))
        {
            uint32_t kdx; /* glitch at an end: drop it */

            for (kdx = idx; (kdx + 1U) < num; kdx++)
            {
                p_widths[kdx] = p_widths[kdx + 1U];
            }
            num--;
        }
        else
        {
            uint32_t kdx;

            p_widths[idx - 1U] += p_widths[idx] + p_widths[idx + 1U];
            for (kdx = idx; (kdx + 2U) < num; kdx++)
            {
                p_widths[kdx] = p_widths[kdx + 2U];
            }
            num -= 2U;
            idx = (idx > 1U) ? (idx - 1U) : 0U;
        }
    }

    /* Chatter removal can expose a framed letter after more leading tape
     * than the legacy two-element trim allowance. Keep full start/stop checks.
     */
    if (code39_find_letter(p_widths, num, p_out, NULL))
    {
        if (p_used != NULL)
        {
            *p_used = 29U;
        }
        return (true);
    }

    for (lead = 0U; lead <= CODE39_SCAN_TRIM; lead++)
    {
        for (trail = 0U; trail <= CODE39_SCAN_TRIM; trail++)
        {
            uint32_t len;

            if ((lead + trail) >= num)
            {
                continue;
            }
            len = num - lead - trail;
            if (((SYMBOL_STRIDE - 1U) == (len % SYMBOL_STRIDE)) &&
                code39_decode(&p_widths[lead], len, p_out))
            {
                if (p_used != NULL)
                {
                    *p_used = len;
                }
                return (true);
            }
        }
    }
    return (false);
}

bool
code39_decode (uint32_t const * p_widths, uint32_t count,
               code39_result_t * p_out)
{
    if ((NULL == p_widths) || (NULL == p_out) ||
        ((count % SYMBOL_STRIDE) != (SYMBOL_STRIDE - 1U)))
    {
        return (false);
    }

    return (decode_direction(p_widths, count, false, p_out) ||
            decode_direction(p_widths, count, true, p_out));
}

/* Inspect each possible start in order. Once a start marker is recognised,
 * its direction applies to the payload AND stop marker. A bad payload/stop
 * discards only that candidate, allowing overlapping starts to resynchronise.
 */
bool
code39_probe_letter (uint32_t const * p_widths, uint32_t count,
                     code39_result_t * p_out, code39_frame_info_t * p_frame)
{
    uint32_t offset;
    if (p_frame != NULL)
    {
        *p_frame = (code39_frame_info_t){ CODE39_WAIT_START, 0U, false };
    }
    if ((NULL == p_widths) || (NULL == p_out) || (count < 9U))
    {
        return (false);
    }

    for (offset = 0U; offset <= (count - 9U); offset++)
    {
        uint32_t             available       = count - offset;
        uint32_t const *     p_w             = &p_widths[offset];
        bool                 b_reversed      = false;
        uint8_t              letter          = NONE_INDEX;
        uint16_t             payload_pattern = 0U;
        uint8_t              idx;
        code39_frame_stage_t stage = CODE39_READ_LETTER;
        if (classify(p_w, false, 0U, 9U, false) != PATTERN_STAR)
        {
            if (classify(p_w, true, 0U, 9U, false) != PATTERN_STAR)
            {
                continue;
            }
            b_reversed = true;
        }
        if ((available > 9U) && (0U == p_w[9]))
        {
            continue;
        }
        if (available >= 19U)
        {
            payload_pattern = classify(&p_w[10], b_reversed, 0U, 9U, true);
            for (idx = 0U; idx < CODE39_SYMBOL_COUNT; idx++)
            {
                if (g_patterns[idx] == payload_pattern)
                {
                    letter = idx;
                    break;
                }
            }
            if (NONE_INDEX == letter)
            {
                continue;
            }
            stage = CODE39_WAIT_STOP;
        }
        if ((available > 19U) && (0U == p_w[19]))
        {
            continue;
        }
        if (available >= 29U)
        {
            if ((classify(&p_w[20], b_reversed, 0U, 9U, false) !=
                 PATTERN_STAR) ||
                !gap_fits(p_w, b_reversed, 0U, 29U, PATTERN_STAR) ||
                !gap_fits(p_w, b_reversed, SYMBOL_STRIDE, 29U, payload_pattern))
            {
                continue;
            }
            stage = CODE39_FRAME_COMPLETE;
        }
        if (p_frame != NULL)
        {
            *p_frame = (code39_frame_info_t){ stage, offset, b_reversed };
        }
        if (stage != CODE39_FRAME_COMPLETE)
        {
            return (false);
        }
        p_out->data[0]  = g_chars[letter];
        p_out->data[1]  = '\0';
        p_out->length   = 1U;
        p_out->reversed = b_reversed;
        return (true);
    }
    return (false);
}

bool
code39_find_letter (uint32_t const * p_widths, uint32_t count,
                    code39_result_t * p_out, uint32_t * p_offset)
{
    code39_frame_info_t frame;
    if (!code39_probe_letter(p_widths, count, p_out, &frame))
    {
        return (false);
    }
    if (p_offset != NULL)
    {
        *p_offset = frame.offset;
    }
    return (true);
}

/*** end of file ***/
