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
#define US_PER_CM (58U)
#define TRIG_PULSE_US (12U)
#define SERVO_DIV (125U)
#define SERVO_TOP (19999U)
#define PINGS_PER_ANGLE (3)
#define CAR_SERVO_LEFT_IS_HIGH (1)
static ID g_echo_sem = 0;
static volatile uint32_t g_rise_us = 0U;
static volatile uint32_t g_width_us = 0U;
static uint32_t g_servo_deg = CAR_SERVO_CENTRE_DEG;

static void
echo_isr (uint32_t pin, uint32_t edges, uint32_t now_us)
{
    (void)edges;
    if (hal_gpio_get(pin))
    {
        g_rise_us = now_us;
    }
    else if (g_rise_us != 0U)
    {
        g_width_us = now_us - g_rise_us;
        g_rise_us  = 0U;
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
    uint32_t cm;

    (void)tk_wai_sem(g_echo_sem, 1, TMO_POL);          /* drop stale signal */
    g_rise_us  = 0U;
    g_width_us = 0U;
    hal_gpio_put(CAR_PIN_US_TRIG, true);
    hal_delay_us(TRIG_PULSE_US);
    hal_gpio_put(CAR_PIN_US_TRIG, false);

    if (tk_wai_sem(g_echo_sem, 1, (TMO)((CAR_ECHO_TIMEOUT_US / 1000U) + 2U)) < E_OK)
    {
        return ((uint16_t)CAR_US_NO_ECHO_CM);
    }
    cm = g_width_us / US_PER_CM;
    return ((uint16_t)((cm > CAR_US_MAX_CM) ? CAR_US_NO_ECHO_CM : cm));
}

void
drv_obstacle_servo_to (uint32_t deg)
{
    uint32_t phys = CAR_SERVO_LEFT_IS_HIGH ? deg : (180U - deg);
    uint32_t us   = (uint32_t)CAR_SERVO_MIN_US +
                    ((phys * (uint32_t)(CAR_SERVO_MAX_US - CAR_SERVO_MIN_US)) / 180U);

    hal_pwm_set(CAR_PIN_SERVO, us);
    if (deg != g_servo_deg)
    {
        /* settle time scales with the angle travelled (min 1 step) */
        uint32_t delta = (deg > g_servo_deg) ? (deg - g_servo_deg) : (g_servo_deg - deg);
        uint32_t ms    = CAR_SERVO_SETTLE_MS * ((delta + 29U) / 30U);

        (void)tk_dly_tsk((TMO)ms);
    }
    g_servo_deg = deg;
    car_atomic_write(&g_obstacle_word,
                     (car_atomic_read(&g_obstacle_word) & ~(0xFFUL << OW_SERVO_SHIFT)) |
                     ((deg & 0xFFUL) << OW_SERVO_SHIFT));
}

/* Median of three pings at the current angle (rejects single outliers). */
uint16_t
drv_obstacle_ping_median (void)
{
    uint16_t v[PINGS_PER_ANGLE];
    uint16_t t;
    int32_t  i;

    for (i = 0; i < PINGS_PER_ANGLE; i++)
    {
        v[i] = obstacle_ping_cm();
        (void)tk_dly_tsk(CAR_PERIOD_US_MS);
    }
    if (v[0] > v[1]) { t = v[0]; v[0] = v[1]; v[1] = t; }
    if (v[1] > v[2]) { t = v[1]; v[1] = v[2]; v[2] = t; }
    if (v[0] > v[1]) { t = v[0]; v[0] = v[1]; v[1] = t; }
    return (v[1]);
}

bool drv_obstacle_init(void)
{
    T_CSEM csem = { .exinf = NULL, .sematr = TA_TFIFO, .isemcnt = 0, .maxsem = 1 };

    g_echo_sem = tk_cre_sem(&csem);
    hal_gpio_output(CAR_PIN_US_TRIG, false);        /* SIO only, never PWM5A */
    hal_gpio_input(CAR_PIN_US_ECHO, HAL_PULL_DOWN);
    hal_pwm_init(CAR_PIN_SERVO, SERVO_DIV, SERVO_TOP);
    drv_obstacle_servo_to(CAR_SERVO_CENTRE_DEG);

    return ((g_echo_sem > 0) &&
            hal_gpio_irq_attach(CAR_PIN_US_ECHO, HAL_EDGE_BOTH, echo_isr));
}
