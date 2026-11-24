/** @file subsystem3_test.c
 * @brief Non-actuating on-target checks; execution requires explicit hardware
 * approval.
 *
 * Built only into the test image (make TEST=1 -> APP_TEST=1). The normal
 * firmware compiles this file to nothing. Only the pure line, junction,
 * edge-filter and Code 39 functions are called, on local data: no IR pin,
 * timer or shared variable is touched.
 * IDs S3-U02 to S3-U06 are already used for earlier records in
 * testing/subsystem3/TEST_LOG.md, so the new checks continue after them.
 */
#include "subsystem3_test.h"
#include "subsystem3.h"
#include "../test_report.h"
#include "car_config.h"
#include "code39.h"
#include "edge_filter.h"
#include "line_logic.h"

#if APP_TEST
#define NARROW_W   (10U)
#define WIDE_W     (25U)
#define SCAN_ELEMS (29U) /* start + gap + letter + gap + stop */

/* Bar/space widths for "*<letter>*" from 9-element n/w patterns. */
static void
build_scan (char const * p_letter, uint32_t * p_widths, bool b_reverse)
{
    static char const star[] = "nwnnwnwnn";
    char const *      p_parts[3];
    uint32_t          widths[SCAN_ELEMS];
    uint32_t          count = 0U;
    uint32_t          part;
    uint32_t          elem;

    p_parts[0] = star;
    p_parts[1] = p_letter;
    p_parts[2] = star;
    for (part = 0U; part < 3U; part++)
    {
        for (elem = 0U; elem < 9U; elem++)
        {
            widths[count] = ('w' == p_parts[part][elem]) ? WIDE_W : NARROW_W;
            count++;
        }
        if (part < 2U)
        {
            widths[count] = NARROW_W; /* inter-character gap */
            count++;
        }
    }
    for (elem = 0U; elem < SCAN_ELEMS; elem++)
    {
        p_widths[elem] =
            b_reverse ? widths[SCAN_ELEMS - 1U - elem] : widths[elem];
    }
}

/* Feed @p samples line-sensor samples of 5 ms; returns junctions seen. */
static int32_t
feed_junction (junction_t * p_junction, bool b_left, bool b_right,
               int32_t samples)
{
    int32_t hits = 0;
    int32_t sample;

    for (sample = 0; sample < samples; sample++)
    {
        if (junction_step(p_junction, b_left, b_right, 5))
        {
            hits++;
        }
    }
    return (hits);
}

void
subsystem3_test (void)
{
    TEST_INIT();
    uint32_t        widths[SCAN_ELEMS];
    code39_result_t result;
    line_cfg_t      cfg = { 0 };
    line_logic_t    line;
    junction_t      junction;
    edge_filter_t   filter;
    bc_edge_t       raw   = { 0 };
    bc_edge_t       clean = { 0 };
    char            letter;
    bool            b_all_ok = true;

    /* Cast: string literal passed as the T-Monitor UB pointer type. */
    TEST_CHECK("S3-U01",
               code39_char(code39_index('W')) == 'W' &&
                   code39_index('?') == 63U,
               "Code 39 symbol validation");

    for (letter = 'A'; letter <= 'Z'; letter++)
    {
        b_all_ok = b_all_ok && (code39_char(code39_index(letter)) == letter);
    }
    for (letter = '0'; letter <= '9'; letter++)
    {
        b_all_ok = b_all_ok && (code39_char(code39_index(letter)) == letter);
    }
    /* Cast: string literal passed as the T-Monitor UB pointer type. */
    TEST_CHECK("S3-U07", b_all_ok, "Code 39 index round trip for A-Z and 0-9");

    /* 'A' = wnnnnwnnw, decoded in both scan directions. */
    build_scan("wnnnnwnnw", widths, false);
    b_all_ok = code39_decode(widths, SCAN_ELEMS, &result) &&
               (1U == result.length) && ('A' == result.data[0]) &&
               !result.reversed;
    build_scan("wnnnnwnnw", widths, true);
    b_all_ok = b_all_ok && code39_decode(widths, SCAN_ELEMS, &result) &&
               (1U == result.length) && ('A' == result.data[0]) &&
               result.reversed;
    /* Cast: string literal passed as the T-Monitor UB pointer type. */
    TEST_CHECK("S3-U08", b_all_ok, "Code 39 'A' decoded forward and reversed");

    /* Straddle sensors: both white = centred; tape under one = steer to it. */
    cfg.steer_base       = CAR_LINE_STEER_MM_S;
    cfg.steer_growth     = CAR_LINE_STEER_GROWTH;
    cfg.steer_max        = CAR_LINE_STEER_MAX_MM_S;
    cfg.lost_ms          = CAR_LINE_LOST_STRADDLE_MS;
    cfg.straddle         = true;
    cfg.steer_release_ms = CAR_LINE_STEER_RELEASE_MS;
    line_logic_init(&line, &cfg);
    line_logic_step(&line, false, false, 5);
    b_all_ok =
        (LINE_POS_CENTRED == line.pos) && (0 == line.steer) && !line.lost;
    line_logic_step(&line, true, false, 5);
    {
        int32_t steer_left = line.steer;

        line_logic_init(&line, &cfg);
        line_logic_step(&line, false, false, 5);
        line_logic_step(&line, false, true, 5);
        /* Cast: string literal passed as the T-Monitor UB pointer type. */
        TEST_CHECK("S3-U09", b_all_ok && (steer_left > 0) && (line.steer < 0),
                   "line steering toward the sensor on the tape");
    }

    /* A real crossing gives one junction; a 25 ms blip gives none. */
    junction_init(&junction, CAR_JUNCTION_CONFIRM_SAMPLES,
                  CAR_JUNCTION_REARM_SAMPLES, CAR_JUNCTION_APPROACH_MS);
    {
        int32_t crossing = feed_junction(&junction, false, false, 100);

        crossing += feed_junction(&junction, true, true, 40);
        crossing += feed_junction(&junction, false, false, 100);
        junction_init(&junction, CAR_JUNCTION_CONFIRM_SAMPLES,
                      CAR_JUNCTION_REARM_SAMPLES, CAR_JUNCTION_APPROACH_MS);
        {
            int32_t blip = feed_junction(&junction, false, false, 100);

            blip += feed_junction(&junction, true, true, 5);
            blip += feed_junction(&junction, false, false, 100);
            /* Cast: string literal passed as the T-Monitor UB pointer type. */
            TEST_CHECK("S3-U10", (1 == crossing) && (0 == blip),
                       "junction: crossing counted once, short blip ignored");
        }
    }

    /* Edge filter: a 500 us glitch is dropped, a held change is accepted. */
    ef_init(&filter, 1U, CAR_BARCODE_GLITCH_US);
    raw.pos   = 0;
    raw.t_us  = 1000U;
    raw.level = 0U;
    {
        uint32_t accepted = ef_feed(&filter, &raw, &clean);

        raw.t_us  = 1500U;
        raw.level = 1U; /* back after 500 us: a glitch */
        accepted += ef_feed(&filter, &raw, &clean);
        accepted += ef_poll(&filter, 10000U, &clean);
        b_all_ok  = (0U == accepted);
        raw.t_us  = 20000U;
        raw.level = 0U; /* a real bar edge */
        accepted  = ef_feed(&filter, &raw, &clean);
        accepted +=
            ef_poll(&filter, 20000U + CAR_BARCODE_GLITCH_US + 1U, &clean);
        /* Cast: string literal passed as the T-Monitor UB pointer type. */
        TEST_CHECK("S3-U11",
                   b_all_ok && (1U == accepted) && (0U == clean.level),
                   "barcode edge filter drops a glitch, keeps a real edge");
    }

    /* Cast: string literal passed as the T-Monitor UB pointer type. */
    TEST_SUMMARY("subsystem3");
}
#endif

/*** end of file ***/
