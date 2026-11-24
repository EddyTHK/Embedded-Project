/** @file code39.h
 *
 * @brief Code 39 decoder from bar/space widths (pure logic, host-testable).
 *
 * VERIFIED against the supplied samples: every course barcode is Code 39
 * with '*' start/stop around one data symbol (*A*, *F*, *Z*, *W*, *X*, *Y*),
 * 29 elements.  Widths may be in any unit (encoder counts or microseconds)
 * because each 9-element symbol is classified by ratio: its 3 widest
 * elements are "wide", with a separate bar/space comparison fallback for
 * comparator width bias (two wide bars, one wide space). Codes read backwards
 * are detected and decoded by reversing the element list.
 */
#ifndef CODE39_H
#define CODE39_H

#include <stdint.h>
#include <stdbool.h>

#define CODE39_ELEMENTS_PER_SYMBOL (9U)
#define CODE39_MAX_DATA            (4U)
#define CODE39_SYMBOL_COUNT        (43U)

typedef struct
{
    char    data[CODE39_MAX_DATA + 1U]; /* decoded text, '*' removed */
    uint8_t length;                     /* data characters           */
    bool    reversed;                   /* scanned right-to-left     */
} code39_result_t;

/**
 * @param p_widths  alternating bar, space, bar ... widths (starts on a bar)
 * @param count     number of elements; must be 10*n - 1 for n symbols
 */
bool code39_decode(uint32_t const * p_widths, uint32_t count,
                   code39_result_t * p_out);

/**
 * Tolerant decode of a real sensor scan (2026-10-29, "barcode not decoded"):
 *  - clean framed letters are tried before any widths are modified;
 *  - @p min_width caps the chatter merge threshold in the same width units;
 *    the actual threshold adapts to half the captured narrow-width estimate
 *    (marker widths, or a median fallback); 0 disables merging;
 *  - up to CODE39_SCAN_TRIM spurious elements at either end (the line's
 *    edge, a scrap of tape, starting mid-quiet-zone) are tried off;
 *  - polarity-free: element 0 is taken as a bar because a scan always starts
 *    from the white quiet zone, so the sensor's black level setting does
 *    not matter here.
 * @p p_widths is modified (merging) and must hold @p count entries.
 * @return true on a valid *X* frame; @p p_used gets the element count used.
 */
#define CODE39_SCAN_TRIM (2U)
/* Four data symbols plus two markers, gaps, and optional end trimming. */
#define CODE39_SCAN_MAX_ELEMENTS                                               \
    ((CODE39_MAX_DATA + 2U) * 10U - 1U + 2U * CODE39_SCAN_TRIM)
uint32_t code39_glitch_limit(uint32_t const * p_widths, uint32_t count,
                             uint32_t max_width);
bool code39_decode_scan(uint32_t * p_widths, uint32_t count, uint32_t min_width,
                        code39_result_t * p_out, uint32_t * p_used);

/** Index 0..42 of a Code 39 data character, or 63 if not one. */
uint8_t code39_index(char c_val);
char    code39_char(uint8_t index);

/** Find a complete single-character *X* frame in a bounded width buffer.
 * Leaves input untouched; rejects partial frames. Used on each new edge to
 * recover after leading tape/noise without waiting for an inactivity gap. */
bool code39_find_letter(uint32_t const * p_widths, uint32_t count,
                        code39_result_t * p_out, uint32_t * p_offset);

typedef enum
{
    CODE39_WAIT_START = 0,
    CODE39_READ_LETTER,
    CODE39_WAIT_STOP,
    CODE39_FRAME_COMPLETE
} code39_frame_stage_t;

typedef struct
{
    code39_frame_stage_t stage;
    uint32_t             offset; /* widths before the surviving start marker */
    bool reversed; /* locked by the start marker, not the payload */
} code39_frame_info_t;

/* Probe a bounded snapshot, including partial frames from nine widths onward.
 * Failed candidates resynchronise at subsequent offsets. No widths are kept
 * between calls, so switching from time to distance cannot mix units. */
bool code39_probe_letter(uint32_t const * p_widths, uint32_t count,
                         code39_result_t *     p_out,
                         code39_frame_info_t * p_frame);

#endif /* CODE39_H */

/*** end of file ***/
