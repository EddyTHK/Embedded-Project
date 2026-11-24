/** @file car_status.c
 *
 * @brief Storage for the shared status words (see car_status.h).
 */
#include "car_status.h"

volatile uint32_t g_sys_status  = 0U;
volatile uint32_t g_barcode_map = 0U;
volatile uint32_t g_motion_word = 0U;
volatile int32_t  g_enc_l       = 0;
volatile int32_t  g_enc_r       = 0;
volatile uint32_t g_distance_mm = 0U;
/* Cast: constant fits uint32_t. */
volatile uint32_t g_line_word     = (uint32_t)LINE_POS_LOST << LW_POS_SHIFT;
volatile uint32_t g_terrain_word  = CAR_HUMP_INVALID_MM;
volatile uint32_t g_obstacle_word = CAR_US_NO_ECHO_CM;
volatile uint32_t g_steer_word    = MOTION_STEER_BIAS;

/*** end of file ***/
