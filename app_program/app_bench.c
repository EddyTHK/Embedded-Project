/** @file app_bench.c
 * @brief Recovered boot diagnostics; sensor mode runs without autonomous tasks.
 */
#include "app_bench.h"
#include "app.h"
#include "drv_gpio.h"
#include "car_pins.h"
#include "subsystem2/subsystem2.h"
#include "subsystem2/motion_task.h"
#include "subsystem4/drv_lsm303.h"
#include "subsystem5/obstacle_task.h"

static void
sensor_test (void)
{
    /* Cast: string literal passed as the T-Monitor UB pointer type. */
    tm_printf((UB *)"\n=== SENSOR TEST (motors off) - turn wheels by hand ===\n"
                    "v20.84: press GP20 for an obstacle SCAN + left/right "
                    "decision (car does not move)\n");
    for (;;)
    {
        if (!hal_gpio_get(CAR_PIN_BUTTON_1))
        {
            /* Cast: string literal passed as the T-Monitor UB pointer type. */
            tm_printf((UB *)"\n[bench] scanning...\n");
            obstacle_bench_scan();
            while (!hal_gpio_get(CAR_PIN_BUTTON_1))
            {
                /* Cast: result deliberately unused. */
                (void)tk_dly_tsk(20); /* wait for release */
            }
        }
        int16_t  ax_val = 0;
        int16_t  ay_val = 0;
        int16_t  az_val = 0;
        int16_t  mx_val = 0;
        int16_t  my_val = 0;
        int16_t  mz_val = 0;
        bool     b_acc  = lsm303_read_accel(&ax_val, &ay_val, &az_val);
        bool     b_mag  = lsm303_read_mag(&mx_val, &my_val, &mz_val);
        uint32_t el_val;
        uint32_t er_val;

        motion_encoder_errors(&el_val, &er_val);
        /* Casts: string literal passed as the T-Monitor UB pointer type;
         * widening, int32_t always fits int; widening, uint32_t always fits
         * unsigned int; widening, _Bool always fits unsigned int; widening,
         * uint16_t always fits unsigned int; widening, int16_t always fits int.
         */
        tm_printf(
            (UB *)"enc L=%d R=%d (err %u/%u)  IR line1=%u line2=%u barcode=%u  "
                  "US=%ucm  acc%s=%d,%d,%d  mag%s=%d,%d,%d\n",
            (int)g_enc_l, (int)g_enc_r, (unsigned)el_val, (unsigned)er_val,
            (unsigned)hal_gpio_get(CAR_PIN_IR_LINE_1),
            (unsigned)hal_gpio_get(CAR_PIN_IR_LINE_2),
            (unsigned)hal_gpio_get(CAR_PIN_IR_BARCODE),
            (unsigned)obstacle_ping_cm(), b_acc ? "" : "(none)", (int)ax_val,
            (int)ay_val, (int)az_val, b_mag ? "" : "(none)", (int)mx_val,
            (int)my_val, (int)mz_val);
        /* Cast: result deliberately unused. */
        (void)tk_dly_tsk(200);
    }
}

static void
straight_test (void)
{
    motion_cmd_msg_t msg = { 0 };
    int32_t          l0_val;
    int32_t          r0_val;

    /* Cast: string literal passed as the T-Monitor UB pointer type. */
    tm_printf((UB *)"\n=== STRAIGHT TEST - 500 mm forward in 3 s; mark the "
                    "start ===\n");
    /* Cast: result deliberately unused. */
    (void)tk_dly_tsk(3000);
    l0_val    = g_enc_l;
    r0_val    = g_enc_r;
    msg.op    = MOTION_OP_FORWARD;
    msg.speed = CAR_CRUISE_MM_S;
    msg.arg   = 500U;
    msg.seq   = 1U;
    car_send(g_motion_q, &msg);
    /* Cast: result deliberately unused. */
    (void)tk_dly_tsk(8000);
    /* Casts: string literal passed as the T-Monitor UB pointer type; widening,
     * int32_t always fits int; constant fits int. */
    tm_printf((UB *)"counts: left %d, right %d.  Measure the real distance D "
                    "mm, then set\n"
                    "CAR_ENC_COUNTS_PER_REV = current x 500 / D (now %d).\n",
              (int)(g_enc_l - l0_val), (int)(g_enc_r - r0_val),
              (int)CAR_ENC_COUNTS_PER_REV);

    /* v20.11 turn test: four 90 deg right turns = one full circle. */
    {
        int32_t kdx;
        /* Cast: string literal passed as the T-Monitor UB pointer type. */
        tm_printf((UB *)"\n=== TURN TEST - 4 x 90 deg RIGHT, then 4 x 90 deg "
                        "LEFT (each should be one full circle).\n"
                        "Put a strip of tape along the car's side now. "
                        "Starting in 5 s ===\n");
        /* Cast: result deliberately unused. */
        (void)tk_dly_tsk(5000);
        for (kdx = 0; kdx < 4; kdx++)
        {
            msg.op    = MOTION_OP_TURN_RIGHT;
            msg.speed = CAR_TURN_MM_S;
            msg.arg   = 90U;
            /* Cast: widening to the field type, masked to the field width. */
            msg.seq = (uint32_t)(2 + kdx) & 0xFU;
            car_send(g_motion_q, &msg);
            /* Cast: result deliberately unused. */
            (void)tk_dly_tsk(4000);
            /* Casts: string literal passed as the T-Monitor UB pointer type;
             * widening, int always fits int. */
            tm_printf((UB *)"turn %d of 4 done\n", (int)(kdx + 1));
        }
        /* Casts: string literal passed as the T-Monitor UB pointer type;
         * constant fits int. */
        tm_printf((UB *)"RIGHT: note how far the car really turned in total, A "
                        "deg (360 = back on\n"
                        "the tape; 270 = a quarter short).  "
                        "CAR_TURN_SCALE_R_PCT = %d x 360 / A.\n"
                        "Realign the car on the tape now - LEFT turns start in "
                        "10 s.\n",
                  (int)CAR_TURN_SCALE_R_PCT);
        /* Cast: result deliberately unused. */
        (void)tk_dly_tsk(10000);
        for (kdx = 0; kdx < 4; kdx++)
        {
            msg.op    = MOTION_OP_TURN_LEFT;
            msg.speed = CAR_TURN_MM_S;
            msg.arg   = 90U;
            /* Cast: widening to the field type, masked to the field width. */
            msg.seq = (uint32_t)(6 + kdx) & 0xFU;
            car_send(g_motion_q, &msg);
            /* Cast: result deliberately unused. */
            (void)tk_dly_tsk(4000);
            /* Casts: string literal passed as the T-Monitor UB pointer type;
             * widening, int always fits int. */
            tm_printf((UB *)"left turn %d of 4 done\n", (int)(kdx + 1));
        }
        /* Casts: string literal passed as the T-Monitor UB pointer type;
         * constant fits int. */
        tm_printf(
            (UB *)"LEFT: total B deg.  CAR_TURN_SCALE_L_PCT = %d x 360 / B.\n",
            (int)CAR_TURN_SCALE_L_PCT);
    }
    for (;;)
    {
        /* Cast: result deliberately unused. */
        (void)tk_slp_tsk(TMO_FEVR);
    }
}

void
app_bench_select (void)
{
    bool b_first;
    bool b_second;

    /* Cast: result deliberately unused. */
    (void)tk_dly_tsk(50U);
    b_first  = !hal_gpio_get(CAR_PIN_BUTTON_1);
    b_second = !hal_gpio_get(CAR_PIN_BUTTON_2);
    if (b_first && b_second)
    {
        g_app_mode = APP_MODE_STRAIGHT;
    }
    else if (b_second)
    {
        g_app_mode = APP_MODE_SENSOR;
    }
    else if (b_first)
    {
        g_app_mode = APP_MODE_MOTOR;
    }
    else
    {
        g_app_mode = APP_MODE_NORMAL;
    }
}

void
app_bench_run (void)
{
    switch (g_app_mode)
    {
        case APP_MODE_SENSOR:
            sensor_test();
            break;
        case APP_MODE_MOTOR:
            subsystem2_motor_test();
            break;
        case APP_MODE_STRAIGHT:
            straight_test();
            break;
        case APP_MODE_NORMAL:
        default:
            break;
    }
}

/*** end of file ***/
