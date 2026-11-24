/** @file drv_obstacle.c
 * @brief Recovered HC-SR04 echo capture and servo PWM, owned by Buddy 5.
 */
#include <tk/tkernel.h>
#include "car_pins.h"
#include "car_config.h"
#include "car_status.h"
#include "car_atomic.h"
#include "drv_gpio.h"
#include "drv_obstacle.h"
#define US_PER_CM       (58U)
#define TRIG_PULSE_US   (12U)
#define SERVO_DIV       (125U)
#define SERVO_TOP       (19999U)
#define PINGS_PER_ANGLE (3)
#ifndef CAR_SERVO_LEFT_IS_HIGH
#define CAR_SERVO_LEFT_IS_HIGH (1)
#endif
_Static_assert(CAR_PIN_SERVO == 12U,
               "servo pins GP12-GP15 below assume GP12 is the claimed one");
static ID                g_echo_sem  = 0;
static volatile uint32_t g_rise_us   = 0U;
static volatile uint32_t g_width_us  = 0U;
static uint32_t          g_servo_deg = CAR_SERVO_CENTRE_DEG;

/* 2026-10-30 car log: the servo never moved - every scan sample read the
 * same straight-ahead distance.  This code drove only GP12, but the
 * design review left the servo header open ("GP12-GP15, exact port to
 * confirm").  On the Robo Pico, GP12-GP15 are wired to the four servo
 * headers, so the same 50 Hz pulse now goes to all four: the servo moves in
 * whichever header it is plugged into.  Lock to one pin once confirmed.  */
#define SERVO_FIRST_PIN (12U)
#define SERVO_LAST_PIN  (15U)
/* 2026-10-30: the servo/sensor kept falling off at ~100 deg/s; now 1 deg
 * every 25 ms = 40 deg/s, and a longer settle before each ping.          */
#define SERVO_RAMP_DEG      (1U)   /* degrees per step (25 deg/s)    */
#define SERVO_RAMP_MS       (40U)  /* v20.8: was 25 ms (40 deg/s)    */
#define SERVO_SETTLE_END_MS (200U) /* stop wobbling before a ping    */

static void
echo_isr (uint32_t pin, uint32_t edges, uint32_t now_us)
{
    /* Cast: result deliberately unused. */
    (void)edges;
    if (hal_gpio_get(pin))
    {
        g_rise_us = now_us;
    }
    else if (g_rise_us != 0U)
    {
        g_width_us = now_us - g_rise_us;
        g_rise_us  = 0U;
        /* Cast: result deliberately unused. */
        (void)tk_sig_sem(g_echo_sem, 1);
    }
    else
    {
        /* falling edge without a rise: ignore */
    }
}

uint16_t
obstacle_ping_cm (void)
{
    uint32_t cm_val;

    /* Cast: result deliberately unused. */
    (void)tk_wai_sem(g_echo_sem, 1, TMO_POL); /* drop stale signal */
    g_rise_us  = 0U;
    g_width_us = 0U;
    hal_gpio_put(CAR_PIN_US_TRIG, true);
    hal_delay_us(TRIG_PULSE_US);
    hal_gpio_put(CAR_PIN_US_TRIG, false);

    /* Cast: constant fits TMO. */
    if (tk_wai_sem(g_echo_sem, 1, (TMO)((CAR_ECHO_TIMEOUT_US / 1000U) + 2U)) <
        E_OK)
    {
        /* Cast: constant fits uint16_t. */
        return ((uint16_t)CAR_US_NO_ECHO_CM);
    }
    cm_val = g_width_us / US_PER_CM;
    /* Cast: the value is at most CAR_US_MAX_CM or CAR_US_NO_ECHO_CM (511),
     * fits uint16_t. */
    return ((uint16_t)((cm_val > CAR_US_MAX_CM) ? CAR_US_NO_ECHO_CM : cm_val));
}

static void
servo_write (uint32_t deg)
{
    /* Logic angles (obstacle_logic.c, x = d*cos(a), + = left): BELOW 90 is
     * LEFT.  On this car a higher pulse turns the sensor LEFT, so the
     * physical angle is 180 - logic.  2026-10-30 car log: with the two
     * equal the scan was mirrored - a box on the left was planned as if on
     * the right, so the car kept choosing to go left, into the box.      */
    /* v20.10: centre trim (logic degrees) - the horn may sit a spline tooth
     * off after being re-fitted, which shifts every scan reading sideways. */
    /* Cast: deg is a servo angle of 0..180, fits int32_t. */
    int32_t  t_val = (int32_t)deg;
    uint32_t td_val;
    /* v20.88 team 09:40: told 135 (45 deg right) the sensor only reached
     * ~110-120 - the servo travels short on the RIGHT, so every right-hand
     * echo was booked too far right (box looked shifted right -> car went
     * left; face always "off square" the same way).  Stretch the right
     * half of the command so the sensor really reaches the logic angle. */
    if (t_val > 90)
    {
        t_val = 90 + (((t_val - 90) * 100) / CAR_SERVO_RIGHT_TRAVEL_PCT);
    }
    else if (t_val < 90)
    {
        t_val = 90 - (((90 - t_val) * 100) / CAR_SERVO_LEFT_TRAVEL_PCT);
    }
    else
    {
        /* straight ahead */
    }
    /* v21.04: trim straight onto the servo command (after the per-side
     * travel scaling, so it shifts every angle by the same amount).    */
    /* Cast: constant fits int32_t. */
    t_val += (int32_t)CAR_SERVO_TRIM_DEG;
    /* Cast: clamped to 0..180 first, so it fits uint32_t. */
    td_val        = (uint32_t)((t_val < 0) ? 0 : ((t_val > 180) ? 180 : t_val));
    uint32_t phys = CAR_SERVO_LEFT_IS_HIGH ? (180U - td_val) : td_val;
    /* Cast: constant fits uint32_t. */
    phys = (phys > (uint32_t)CAR_SERVO_PHYS_MAX_DEG)
               ? (uint32_t)CAR_SERVO_PHYS_MAX_DEG
               : phys;
    /* Cast: constant fits uint32_t. */
    phys = (phys < (uint32_t)CAR_SERVO_PHYS_MIN_DEG)
               ? (uint32_t)CAR_SERVO_PHYS_MIN_DEG
               : phys;
    /* Cast: constant fits uint32_t. */
    uint32_t us_val =
        (uint32_t)CAR_SERVO_MIN_US +
        ((phys * (uint32_t)(CAR_SERVO_MAX_US - CAR_SERVO_MIN_US)) / 180U);
    uint32_t pin;

    for (pin = SERVO_FIRST_PIN; pin <= SERVO_LAST_PIN; pin++)
    {
        hal_pwm_set(pin, us_val);
    }
}

/* v20.8: stop sending pulses once the servo is in place.  A servo held
 * under power on the motor battery twitches with every motor current
 * change, which keeps working the sensor loose while the car drives; with
 * no pulse it stops driving and its gears hold the angle.  The next move
 * switches the pulses back on.                                          */
static void
servo_release (void)
{
#if CAR_SERVO_HOLD_ALWAYS
    /* 2026-11-20 19:01 team video: with the pulses off the sensor wires
     * yank the limp servo ~50 deg to the left (also seen on every reset).
     * Keep driving it so it stays where it was told.                  */
#else
    uint32_t pin;

    for (pin = SERVO_FIRST_PIN; pin <= SERVO_LAST_PIN; pin++)
    {
        hal_pwm_set(pin, 0U);
    }
#endif
}

/* Walk the servo to the angle in SERVO_RAMP_DEG steps (a hard jump can
 * shake the sensor off its mount), then let it settle before a ping.    */
/* 2026-11-18: the side look (bypass) left the servo unpowered at 60-75 deg
 * and the stiff sensor wires pulled it back towards the middle, so it
 * never saw the box.  Hold it there with pulses on; the next move (scan or
 * a centre look) releases it again.                                     */
void
drv_obstacle_servo_hold (uint32_t deg)
{
    drv_obstacle_servo_to(deg);
    servo_write((deg > 180U) ? 180U : deg);
}

void
drv_obstacle_servo_to (uint32_t deg)
{
    deg = (deg > 180U) ? 180U : deg;
    while (g_servo_deg != deg)
    {
        if (g_servo_deg < deg)
        {
            g_servo_deg = ((deg - g_servo_deg) > SERVO_RAMP_DEG)
                              ? (g_servo_deg + SERVO_RAMP_DEG)
                              : deg;
        }
        else
        {
            g_servo_deg = ((g_servo_deg - deg) > SERVO_RAMP_DEG)
                              ? (g_servo_deg - SERVO_RAMP_DEG)
                              : deg;
        }
        servo_write(g_servo_deg);
        /* Casts: result deliberately unused; constant fits TMO. */
        (void)tk_dly_tsk((TMO)SERVO_RAMP_MS);
        if (g_servo_deg == deg)
        {
            /* Casts: result deliberately unused; constant fits TMO. */
            (void)tk_dly_tsk((TMO)SERVO_SETTLE_END_MS);
        }
    }
    servo_write(deg);
    /* Casts: result deliberately unused; constant fits TMO. */
    (void)tk_dly_tsk((TMO)SERVO_RAMP_MS);
    servo_release();
    car_atomic_write(&g_obstacle_word, (car_atomic_read(&g_obstacle_word) &
                                        ~(0xFFUL << OW_SERVO_SHIFT)) |
                                           ((deg & 0xFFUL) << OW_SERVO_SHIFT));
}

/* v20.30 fast sweep: jump to the angle and keep driving it (the sweep
 * steps a few degrees at a time, so there is no big jump).            */
void
drv_obstacle_servo_set (uint32_t deg)
{
    deg         = (deg > 180U) ? 180U : deg;
    g_servo_deg = deg;
    servo_write(deg);
    car_atomic_write(&g_obstacle_word, (car_atomic_read(&g_obstacle_word) &
                                        ~(0xFFUL << OW_SERVO_SHIFT)) |
                                           ((deg & 0xFFUL) << OW_SERVO_SHIFT));
}

/* v20.90: the angle last commanded (logic degrees). */
uint32_t
drv_obstacle_servo_deg (void)
{
    return g_servo_deg;
}

void
drv_obstacle_servo_hold_off (void)
{
    servo_release();
}

/* Median of three pings at the current angle (rejects single outliers). */
uint16_t
drv_obstacle_ping_median (void)
{
    uint16_t v_val[PINGS_PER_ANGLE];
    uint16_t t_val;
    int32_t  idx;

    for (idx = 0; idx < PINGS_PER_ANGLE; idx++)
    {
        v_val[idx] = obstacle_ping_cm();
        /* Cast: result deliberately unused. */
        (void)tk_dly_tsk(CAR_PERIOD_US_MS);
    }
    if (v_val[0] > v_val[1])
    {
        t_val    = v_val[0];
        v_val[0] = v_val[1];
        v_val[1] = t_val;
    }
    if (v_val[1] > v_val[2])
    {
        t_val    = v_val[1];
        v_val[1] = v_val[2];
        v_val[2] = t_val;
    }
    if (v_val[0] > v_val[1])
    {
        t_val    = v_val[0];
        v_val[0] = v_val[1];
        v_val[1] = t_val;
    }
    return (v_val[1]);
}

bool
drv_obstacle_init (void)
{
    T_CSEM csem = {
        .exinf = NULL, .sematr = TA_TFIFO, .isemcnt = 0, .maxsem = 1
    };

    g_echo_sem = tk_cre_sem(&csem);
    hal_gpio_output(CAR_PIN_US_TRIG, false); /* SIO only, never PWM5A */
    hal_gpio_input(CAR_PIN_US_ECHO, HAL_PULL_DOWN);
    {
        uint32_t pin;

        for (pin = SERVO_FIRST_PIN; pin <= SERVO_LAST_PIN; pin++)
        {
            hal_pwm_init(pin, SERVO_DIV, SERVO_TOP);
        }
    }
    servo_write(CAR_SERVO_CENTRE_DEG);
    g_servo_deg = CAR_SERVO_CENTRE_DEG;

    return ((g_echo_sem > 0) &&
            hal_gpio_irq_attach(CAR_PIN_US_ECHO, HAL_EDGE_BOTH, echo_isr));
}

/*** end of file ***/
