/** @file drv_motion.c
 * @brief Buddy 2-owned motor PWM and encoder ISR adapter, recovered unchanged.
 */
#include "drv_motion.h"
#include "car_pins.h"
#include "car_config.h"
#include "car_status.h"
#include "drv_gpio.h"
#include "quad.h"

/* Logical wheel -> physical pins (wiring options in car_config.h). */
#if CAR_SWAP_MOTORS
#define MOT_L_A  CAR_PIN_MOTOR_R_A
#define MOT_L_B  CAR_PIN_MOTOR_R_B
#define MOT_R_A  CAR_PIN_MOTOR_L_A
#define MOT_R_B  CAR_PIN_MOTOR_L_B
#else
#define MOT_L_A  CAR_PIN_MOTOR_L_A
#define MOT_L_B  CAR_PIN_MOTOR_L_B
#define MOT_R_A  CAR_PIN_MOTOR_R_A
#define MOT_R_B  CAR_PIN_MOTOR_R_B
#endif

#if CAR_SWAP_ENCODERS
#define ENC_L_A  CAR_PIN_ENC_R_A
#define ENC_L_B  CAR_PIN_ENC_R_B
#define ENC_R_A  CAR_PIN_ENC_L_A
#define ENC_R_B  CAR_PIN_ENC_L_B
#else
#define ENC_L_A  CAR_PIN_ENC_L_A
#define ENC_L_B  CAR_PIN_ENC_L_B
#define ENC_R_A  CAR_PIN_ENC_R_A
#define ENC_R_B  CAR_PIN_ENC_R_B
#endif

static quad_t        g_quad_l;
static quad_t        g_quad_r;

/* ---------------- Encoder ISR (shared GPIO dispatcher) ------------------ */
static uint8_t
read_ab (uint32_t pin_a, uint32_t pin_b)
{
    uint32_t in = hal_gpio_get_all();

    return (uint8_t)((((in >> pin_a) & 1U) << 1U) | ((in >> pin_b) & 1U));
}

static void
enc_isr (uint32_t pin, uint32_t edges, uint32_t now_us)
{
    (void)edges;
    (void)now_us;

    if ((pin == ENC_L_A) || (pin == ENC_L_B))
    {
        int32_t d = quad_step(&g_quad_l, read_ab(ENC_L_A, ENC_L_B));
        g_enc_l += CAR_ENC_L_INVERT ? -d : d;
    }
    else
    {
        int32_t d = quad_step(&g_quad_r, read_ab(ENC_R_A, ENC_R_B));
        g_enc_r += CAR_ENC_R_INVERT ? -d : d;
    }
}

/* ---------------- Motor output ------------------------------------------ */
static void
drive_one (uint32_t pin_a, uint32_t pin_b, int32_t duty)
{
    if (duty > 0)
    {
        hal_pwm_set(pin_b, 0U);
        hal_pwm_set(pin_a, (uint32_t)duty);
    }
    else if (duty < 0)
    {
        hal_pwm_set(pin_a, 0U);
        hal_pwm_set(pin_b, (uint32_t)(-duty));
    }
    else
    {
        hal_pwm_set(pin_a, 0U);          /* both low = brake */
        hal_pwm_set(pin_b, 0U);
    }
}

void
motion_raw_drive (int32_t duty_l, int32_t duty_r)
{
    drive_one(MOT_L_A, MOT_L_B, CAR_MOTOR_L_INVERT ? -duty_l : duty_l);
    drive_one(MOT_R_A, MOT_R_B, CAR_MOTOR_R_INVERT ? -duty_r : duty_r);
}

void
motion_encoder_errors (uint32_t * p_l, uint32_t * p_r)
{
    *p_l = g_quad_l.errors;
    *p_r = g_quad_r.errors;
}

bool drv_motion_init(void)
{
    bool ok = true;

    /* Motors: 10 kHz PWM (datasheet max 20 kHz), all four inputs low. */
    hal_pwm_init(CAR_PIN_MOTOR_L_A, 1U, CAR_PWM_TOP);
    hal_pwm_init(CAR_PIN_MOTOR_L_B, 1U, CAR_PWM_TOP);
    hal_pwm_init(CAR_PIN_MOTOR_R_A, 1U, CAR_PWM_TOP);
    hal_pwm_init(CAR_PIN_MOTOR_R_B, 1U, CAR_PWM_TOP);

    /* Encoders: Hall outputs, pull-ups harmless if push-pull. */
    hal_gpio_input(ENC_L_A, HAL_PULL_UP);
    hal_gpio_input(ENC_L_B, HAL_PULL_UP);
    hal_gpio_input(ENC_R_A, HAL_PULL_UP);
    hal_gpio_input(ENC_R_B, HAL_PULL_UP);
    quad_init(&g_quad_l, read_ab(ENC_L_A, ENC_L_B));
    quad_init(&g_quad_r, read_ab(ENC_R_A, ENC_R_B));
    ok = ok && hal_gpio_irq_attach(ENC_L_A, HAL_EDGE_BOTH, enc_isr);
    ok = ok && hal_gpio_irq_attach(ENC_L_B, HAL_EDGE_BOTH, enc_isr);
    ok = ok && hal_gpio_irq_attach(ENC_R_A, HAL_EDGE_BOTH, enc_isr);
    ok = ok && hal_gpio_irq_attach(ENC_R_B, HAL_EDGE_BOTH, enc_isr);

    return (ok);
}
