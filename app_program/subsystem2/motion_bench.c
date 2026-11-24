/** @file motion_bench.c
 * @brief Recovered lifted-wheel diagnostic, owned exclusively by Buddy 2.
 */
#include "motion_bench.h"
#include "subsystem2.h"
#include "motion_task.h"
#define TEST_DUTY_PCT (35)
void
subsystem2_motor_test (void)
{
    static const char * const names[4] = { "LEFT fwd", "LEFT rev", "RIGHT fwd",
                                           "RIGHT rev" };
    /* Cast: constant fits int32_t. */
    int32_t duty = ((int32_t)CAR_PWM_TOP * TEST_DUTY_PCT) / 100;
    int32_t idx;

    /* Cast: string literal passed as the T-Monitor UB pointer type. */
    tm_printf((
        UB *)"\n=== MOTOR TEST - wheels off the ground! starting in 3 s ===\n");
    /* Cast: result deliberately unused. */
    (void)tk_dly_tsk(3000);
    for (idx = 0; idx < 4; idx++)
    {
        int32_t l0_val = g_enc_l;
        int32_t r0_val = g_enc_r;
        int32_t dl_val = (0 == idx) ? duty : ((1 == idx) ? -duty : 0);
        int32_t dr_val = (2 == idx) ? duty : ((3 == idx) ? -duty : 0);

        motion_raw_drive(dl_val, dr_val);
        /* Cast: result deliberately unused. */
        (void)tk_dly_tsk(1000);
        motion_raw_drive(0, 0);
        /* Cast: result deliberately unused. */
        (void)tk_dly_tsk(500);
        /* Casts: string literal passed as the T-Monitor UB pointer type;
         * widening, int32_t always fits int. */
        tm_printf((UB *)"%-9s : left encoder %+d, right encoder %+d  "
                        "(expect: the named wheel moves, sign + for fwd)\n",
                  names[idx], (int)(g_enc_l - l0_val), (int)(g_enc_r - r0_val));
    }
    /* Cast: string literal passed as the T-Monitor UB pointer type. */
    tm_printf((UB *)"Wrong wheel turned -> CAR_SWAP_MOTORS. Wrong direction -> "
                    "CAR_MOTOR_x_INVERT.\n"
                    "Other encoder counted -> CAR_SWAP_ENCODERS. Negative "
                    "count -> CAR_ENC_x_INVERT.\n");
    for (;;)
    {
        /* Cast: result deliberately unused. */
        (void)tk_slp_tsk(TMO_FEVR);
    }
}

/*** end of file ***/
