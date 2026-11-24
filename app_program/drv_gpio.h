/** @file hal.h
 *
 * @brief Minimal register-level hardware layer for the robot car.
 *
 * Register addresses are VERIFIED against the Pico SDK 2.2.0 RP2040
 * hardware_regs headers (io_bank0.h, pwm.h, sio.h, watchdog.h, intctrl.h).
 *
 * Ownership: one shared GPIO-interrupt dispatcher (IO_IRQ_BANK0) serves the
 * encoders (Buddy 2), the barcode sensor (Buddy 3) and the ultrasonic ECHO
 * (Buddy 5).  Each subsystem registers a callback for its own pins only.
 * Call hal_init() once from usermain() before any subsystem init.
 */
#ifndef HAL_H
#define HAL_H

#include <stdint.h>
#include <stdbool.h>

/* Edge flags passed to / from GPIO interrupt callbacks. */
#define HAL_EDGE_FALL (0x4U)
#define HAL_EDGE_RISE (0x8U)
#define HAL_EDGE_BOTH (HAL_EDGE_FALL | HAL_EDGE_RISE)

typedef enum
{
    HAL_PULL_NONE = 0,
    HAL_PULL_UP,
    HAL_PULL_DOWN
} hal_pull_t;

/** Callback runs in interrupt context: keep it short, no blocking calls. */
typedef void (*hal_gpio_cb_t)(uint32_t pin, uint32_t edges, uint32_t now_us);

bool     hal_init(void);
uint32_t hal_time_us(void);             /* free-running 1 Âµs counter  */
void     hal_delay_us(uint32_t us_val); /* busy wait, short delays only */

void     hal_gpio_input(uint32_t pin, hal_pull_t pull);
void     hal_gpio_output(uint32_t pin, bool b_level);
void     hal_gpio_put(uint32_t pin, bool b_level);
bool     hal_gpio_get(uint32_t pin);
uint32_t hal_gpio_get_all(void);
/** Diagnostic poll of sticky edge flags, even with pin IRQ disabled.
 * Returns HAL_EDGE_* and clears only this pin's edge bits. Never use on a
 * pin with an IRQ callback: such pins return zero without clearing flags. */
uint32_t hal_gpio_take_edges(uint32_t pin);

/** Register @p cb for @p edges on @p pin.  Returns false if unavailable. */
bool hal_gpio_irq_attach(uint32_t pin, uint32_t edges, hal_gpio_cb_t p_cb);

/* Dedicated barcode clock: RP2040 TIMER alarm 3 / IRQ 3, core 0 only.
 * Prepare during initialisation; start only after the application gate.
 * Callback must not block, print, or call kernel services. */
typedef void (*hal_sample_cb_t)(uint32_t now_us);
bool hal_sample_clock_init(uint32_t period_us, hal_sample_cb_t p_cb);
void hal_sample_clock_start(void);

/** Configure a PWM pin: frequency from 125 MHz / div / (top + 1). */
void hal_pwm_init(uint32_t pin, uint32_t div_int, uint32_t top);
void hal_pwm_set(uint32_t pin, uint32_t level);   /* 0..top */
void hal_pwm_release(uint32_t pin, bool b_level); /* back to plain GPIO */

#endif /* HAL_H */

/*** end of file ***/
