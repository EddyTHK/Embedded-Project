/** @file terrain.h
 *
 * @brief Buddy 4 terrain / motion logic (pure, integer, host-testable).
 *
 * Pitch (FR8): from the accelerometer only (the LSM303DLHC has no gyro).
 * Driving acceleration would read as pitch, so the encoder-derived linear
 * acceleration is subtracted from the forward axis before atan2.
 * Hump height (FR8): rise = sum(sin(pitch) * ds) with ds from the wheel
 * encoders; the peak rise of a completed ascent->peak->descent sequence is a
 * confirmed estimate, retracted if evidence becomes invalid (car stopped
 * too long, sequence longer than any hump, sensor fault).
 * Heading (FR9): atan2 of the calibrated magnetometer (running min/max hard-
 * iron calibration); turn rate = heading change per second.
 *
 * Angles are deci-degrees (0.1 deg); accelerations are raw sensor counts
 * scaled by a 1 g reference measured at rest during calibration.
 */
#ifndef TERRAIN_H
#define TERRAIN_H

#include <stdint.h>
#include <stdbool.h>
#include "car_types.h"

#define TERRAIN_CAL_SAMPLES       (50) /* 1 s at 50 Hz, car still          */
#define TERRAIN_DISCARD_NONE      (0U)
#define TERRAIN_DISCARD_STOPPED   (1U) /* still > 3 s on the hump          */
#define TERRAIN_DISCARD_REVERSED  (2U) /* rolled back > TERRAIN_BACK_MM    */
#define TERRAIN_DISCARD_TOO_LONG  (3U) /* longer than any hump             */
#define TERRAIN_DISCARD_TOO_SMALL (4U) /* below min_rise_mm / uncalibrated */
/* tilted past the tilt alarm: tipped, not a hump */
#define TERRAIN_DISCARD_TIPPED (5U)
/* too short / too little lean: steering rocking */
#define TERRAIN_DISCARD_ROCKING (6U)
/* a hump sequence covers at least this much travel */
#define TERRAIN_MIN_LEN_MM (60)
/* one-sided hump must lean >= 4.0 deg (~8 mm on a 114 mm track) */
#define TERRAIN_ONE_SIDE_MIN_DDEG (40)
/* peak |roll| >= 3 deg = hump under one side */
#define TERRAIN_ONE_SIDE_DDEG (30)
#define TERRAIN_BACK_MM (20) /* roll-back tolerated (hand push, wheel slip) */
#define TERRAIN_RATE_WINDOW (25) /* turn rate over 0.5 s at 50 Hz    */

typedef struct
{
    int32_t enter_ddeg;
    int32_t exit_ddeg;
    int32_t confirm;
    int32_t min_rise_mm;
    int32_t max_len_mm;
    int32_t tilt_ddeg;
    int32_t turn_rate_dps;
    int32_t lift_invert_cos_milli; /* negative cosine threshold x1000      */
    int32_t lift_confirm; /* consecutive valid inverted samples; 0 off    */
    int32_t lift_min_mg;  /* plausible gravity magnitude      */
    int32_t lift_max_mg;
    int32_t mag_span; /* counts both axes must sweep before TURNING is trusted
                         (0 = none) */
    int32_t
        wheelbase_mm; /* front support to drive axle; 0 = path integral only */
    int32_t track_mm; /* left to right wheel centres; 0 = no roll estimate */
} terrain_cfg_t;

typedef struct
{
    int16_t ax; /* accel, sensor counts, body frame             */
    int16_t ay;
    int16_t az;
    int16_t mx; /* magnetometer counts                          */
    int16_t my;
    int16_t mz;
    bool    mag_ok;
    int32_t ds_mm_q8;      /* forward travel since last sample (signed)    */
    int32_t lin_acc_mm_s2; /* encoder-derived forward acceleration         */
    int32_t dt_ms;
} terrain_in_t;

typedef struct
{
    terrain_evt_t evt;
    uint8_t       height_mm;
    bool          valid;
    bool          provisional;
} terrain_out_evt_t;

typedef struct
{
    terrain_cfg_t cfg;
    /* calibration */
    int32_t cal_n;
    int32_t sum_ax;
    int32_t sum_ay;
    int32_t sum_az;
    int32_t g_counts; /* |a| at rest                      */
    int32_t rest_ax;  /* level gravity direction */
    int32_t rest_ay;
    int32_t rest_az;
    int32_t pitch0; /* mounting offsets, ddeg           */
    int32_t roll0;
    bool    calibrated;
    /* filtered state */
    int32_t fx; /* low-passed accel, counts x16     */
    int32_t fy;
    int32_t fz;
    int32_t pitch; /* relative to mounting, ddeg       */
    int32_t roll;
    int32_t sp; /* slower-filtered pitch/roll (hump peaks) */
    int32_t sr;
    /* hump */
    terrain_state_t state;
    int32_t         confirm_cnt;
    int32_t         rise_q8; /* mm Q8 since ascent start         */
    int32_t         peak_q8;
    int32_t         len_q8;
    int32_t         still_ms;
    int32_t         pre_len_q8;
    int32_t pre_rise_q8; /* rise while pitch > exit, before the ascent is
                            confirmed */
    int32_t back_q8;     /* roll-back since ascent start     */
    uint8_t discard_why;
    int32_t
        pre_max_pitch; /* steepest nose-up before the ascent was confirmed */
    int32_t max_pitch; /* extremes during the hump, ddeg  */
    int32_t min_pitch;
    int32_t pre_max_roll; /* peak |roll|, ddeg             */
    int32_t max_roll;
    int32_t h_path_mm; /* estimates of the last hump */
    int32_t h_tilt_mm;
    int32_t h_roll_mm;
    int32_t lift_fx; /* raw accel LPF, counts x16    */
    int32_t lift_fy;
    int32_t lift_fz;
    int32_t lift_count; /* consecutive inverted samples     */
    bool    lifted;     /* one event until disarmed         */
    /* Re-level at the start of a run: two 0.5 s blocks of raw accel. */
    int32_t blk_n, blk_s[3], blk_min[3], blk_max[3];
    bool    blk_moved;
    int32_t done_s[2][3]; /* sums of the last two blocks      */
    bool    done_still[2];
    int32_t done_cnt; /* TERRAIN_DISCARD_* of the last discard */
    uint8_t best_mm;  /* highest confirmed hump, 255 none */
    bool    armed;    /* level ground seen since last hump */
    /* heading */
    int16_t mmin[2], mmax[2];
    int32_t fmx; /* low-passed magnetometer, x16     */
    int32_t fmy;
    int16_t hist[TERRAIN_RATE_WINDOW]; /* past headings, ddeg  */
    int32_t hist_n;
    bool    mag_init;
    int32_t heading_ddeg;
    int32_t turn_rate_dps;
    bool    turning;
    bool    tilted;
} terrain_t;

void terrain_init(terrain_t * p_t, terrain_cfg_t const * p_cfg);
/** Feed one sample; returns number of events written to @p p_out (<= 4). */
int32_t terrain_step(terrain_t * p_t, terrain_in_t const * p_in,
                     terrain_out_evt_t p_out[4]);
int32_t terrain_atan2_ddeg(int32_t y_val, int32_t x_val); /* -1800..1800 */
int32_t terrain_sin_q15(int32_t ddeg);

bool terrain_compass_ready(terrain_t const * p_t);
/** Clear confirmation/latch and reset inversion filter to upright (off run). */
void terrain_lift_disarm(terrain_t * p_t);
/** Re-take the level reference from the last ~1 s if the car was still
 *  throughout.  Returns false (reference unchanged) otherwise.          */
bool terrain_relevel(terrain_t * p_t);
#define TERRAIN_BLOCK_SAMPLES (25) /* 0.5 s                         */
#define TERRAIN_STILL_COUNTS  (40) /* accel range allowed in a block */

#endif /* TERRAIN_H */

/*** end of file ***/
