/** @file drv_gpio.c
 *
 * @brief Register-level GPIO, GPIO-IRQ, PWM and timer access (see hal.h).
 */
#include <tk/tkernel.h>
#include "drv_gpio.h"

/* Register access.  Each function returns the address of one RP2040
 * peripheral register (addresses from the Pico SDK hardware_regs). */
static inline volatile uint32_t *
hal_reg32 (uint32_t addr)
{
    /* Cast: integer to pointer; addr is always one of the fixed register
     * addresses below, never computed from run-time data. */
    return ((volatile uint32_t *)addr);
}

/* ---------------- Register map (VERIFIED, Pico SDK hardware_regs) ------- */

#define HAL_RESETS_BASE  (0x4000C000UL)
#define HAL_RESETS_RESET (*hal_reg32(HAL_RESETS_BASE + 0x0UL))
#define HAL_RESETS_DONE  (*hal_reg32(HAL_RESETS_BASE + 0x8UL))
#define HAL_RESET_PWM    (1UL << 14)
#define HAL_RESET_TIMER  (1UL << 21)

#define HAL_IO_BANK0 (0x40014000UL)
#define HAL_FUNC_PWM (4UL)
#define HAL_FUNC_SIO (5UL)

#define HAL_PADS_BANK0    (0x4001C000UL)
#define HAL_PAD_OD        (1UL << 7)
#define HAL_PAD_IE        (1UL << 6)
#define HAL_PAD_DRIVE_4MA (1UL << 4)
#define HAL_PAD_PUE       (1UL << 3)
#define HAL_PAD_PDE       (1UL << 2)
#define HAL_PAD_SCHMITT   (1UL << 1)

#define HAL_SIO_BASE    (0xD0000000UL)
#define HAL_SIO_IN      (*hal_reg32(HAL_SIO_BASE + 0x004UL))
#define HAL_SIO_OUT_SET (*hal_reg32(HAL_SIO_BASE + 0x014UL))
#define HAL_SIO_OUT_CLR (*hal_reg32(HAL_SIO_BASE + 0x018UL))
#define HAL_SIO_OE_SET  (*hal_reg32(HAL_SIO_BASE + 0x024UL))
#define HAL_SIO_OE_CLR  (*hal_reg32(HAL_SIO_BASE + 0x028UL))

#define HAL_PWM_BASE   (0x40050000UL)
#define HAL_PWM_CSR_EN (1UL << 0)

#define HAL_TIMER_RAWL      (*hal_reg32(0x40054028UL))
#define HAL_TIMER_ALARM3    (*hal_reg32(0x4005401CUL))
#define HAL_TIMER_ARMED     (*hal_reg32(0x40054020UL))
#define HAL_TIMER_INTR      (*hal_reg32(0x40054034UL))
#define HAL_TIMER_INTE      (*hal_reg32(0x40054038UL))
#define HAL_SAMPLE_MASK     (1UL << 3)
#define HAL_SAMPLE_IRQ      (3U)
#define HAL_WATCHDOG_TICK   (*hal_reg32(0x4005802CUL))
#define HAL_WDT_TICK_ENABLE (1UL << 9)
#define HAL_XOSC_MHZ        (12UL) /* clk_ref = XOSC (cpu_clock.c) */

#define HAL_IO_IRQ_BANK0 (13U) /* intctrl.h */
#define HAL_IO_IRQ_PRI   (1)   /* above SysTick (3)            */
#define HAL_GPIO_COUNT   (30U)

static inline volatile uint32_t *
hal_gpio_ctrl (uint32_t pin)
{
    return (hal_reg32(HAL_IO_BANK0 + 0x004UL + (pin * 8UL)));
}

static inline volatile uint32_t *
hal_intr (uint32_t reg)
{
    return (hal_reg32(HAL_IO_BANK0 + 0x0F0UL + (reg * 4UL)));
}

static inline volatile uint32_t *
hal_proc0_inte (uint32_t reg)
{
    return (hal_reg32(HAL_IO_BANK0 + 0x100UL + (reg * 4UL)));
}

static inline volatile uint32_t *
hal_proc0_ints (uint32_t reg)
{
    return (hal_reg32(HAL_IO_BANK0 + 0x120UL + (reg * 4UL)));
}

static inline volatile uint32_t *
hal_pad (uint32_t pin)
{
    return (hal_reg32(HAL_PADS_BANK0 + 0x04UL + (pin * 4UL)));
}

static inline volatile uint32_t *
hal_pwm_csr (uint32_t slice)
{
    return (hal_reg32(HAL_PWM_BASE + 0x00UL + (slice * 0x14UL)));
}

static inline volatile uint32_t *
hal_pwm_div (uint32_t slice)
{
    return (hal_reg32(HAL_PWM_BASE + 0x04UL + (slice * 0x14UL)));
}

static inline volatile uint32_t *
hal_pwm_cc (uint32_t slice)
{
    return (hal_reg32(HAL_PWM_BASE + 0x0CUL + (slice * 0x14UL)));
}

static inline volatile uint32_t *
hal_pwm_top (uint32_t slice)
{
    return (hal_reg32(HAL_PWM_BASE + 0x10UL + (slice * 0x14UL)));
}

static hal_gpio_cb_t   g_cb[HAL_GPIO_COUNT];
static bool            gb_irq_ready = false;
static hal_sample_cb_t gp_sample_cb;
static uint32_t        g_sample_period;
static uint32_t        g_sample_next;

static void
hal_sample_isr (UINT intno)
{
    uint32_t now = HAL_TIMER_RAWL;
    /* Cast: result deliberately unused. */
    (void)intno;
    HAL_TIMER_INTR = HAL_SAMPLE_MASK;
    g_sample_next += g_sample_period;
    /* Skip missed deadlines; never create a burst of catch-up interrupts. */
    /* Cast: wrap-safe time compare; the unsigned difference of two timer
     * readings less than 2^31 us apart, read as signed. */
    if ((int32_t)(g_sample_next - now) <= 0)
    {
        g_sample_next = now + g_sample_period;
    }
    HAL_TIMER_ALARM3 = g_sample_next;
    /* Cast: wrap-safe time compare, as above. */
    if ((int32_t)(HAL_TIMER_RAWL - g_sample_next) >= 0)
    {
        g_sample_next    = HAL_TIMER_RAWL + g_sample_period;
        HAL_TIMER_ALARM3 = g_sample_next;
    }
    gp_sample_cb(now);
}

bool
hal_sample_clock_init (uint32_t period_us, hal_sample_cb_t p_cb)
{
    T_DINT dint;
    if ((NULL == p_cb) || (period_us < 250U) || (period_us > 1000000U))
    {
        return (false);
    }
    DisableInt(HAL_SAMPLE_IRQ);
    HAL_TIMER_INTE &= ~HAL_SAMPLE_MASK;
    HAL_TIMER_ARMED = HAL_SAMPLE_MASK;
    HAL_TIMER_INTR  = HAL_SAMPLE_MASK;
    dint.intatr     = TA_HLNG;
    dint.inthdr     = hal_sample_isr;
    if (tk_def_int(HAL_SAMPLE_IRQ, &dint) < E_OK)
    {
        return (false);
    }
    gp_sample_cb    = p_cb;
    g_sample_period = period_us;
    return (true);
}

void
hal_sample_clock_start (void)
{
    g_sample_next  = HAL_TIMER_RAWL + g_sample_period;
    HAL_TIMER_INTR = HAL_SAMPLE_MASK;
    HAL_TIMER_INTE |= HAL_SAMPLE_MASK;
    HAL_TIMER_ALARM3 = g_sample_next;
    EnableInt(HAL_SAMPLE_IRQ, 2); /* below encoder GPIO IRQ, above SysTick */
}

/* -------------------------------------------------------------------------
 * GPIO interrupt dispatcher: one ISR for the whole bank, fans out by pin.
 * Edge flags are acknowledged by writing them back to INTR (write-1-clear).
 * ---------------------------------------------------------------------- */
static void
hal_gpio_isr (UINT intno)
{
    uint32_t now = HAL_TIMER_RAWL;
    uint32_t reg;

    /* Cast: result deliberately unused. */
    (void)intno;
    for (reg = 0U; reg < 4U; reg++)
    {
        uint32_t ints = (*hal_proc0_ints(reg));

        while (ints != 0U)
        {
            /* Cast: ints != 0, so __builtin_ctz() returns 0..31. */
            uint32_t bit   = (uint32_t)__builtin_ctz(ints);
            uint32_t pin   = (reg * 8U) + (bit / 4U);
            uint32_t mask  = 0xFUL << ((bit / 4U) * 4U);
            uint32_t edges = (ints & mask) >> ((bit / 4U) * 4U);

            (*hal_intr(reg)) = ints & mask; /* ack edge events   */
            ints &= ~mask;
            if ((pin < HAL_GPIO_COUNT) && (g_cb[pin] != NULL))
            {
                g_cb[pin](pin, edges & HAL_EDGE_BOTH, now);
            }
        }
    }
}

bool
hal_init (void)
{
    T_DINT dint;

    /* Timer + its 1 Âµs tick, and PWM: the kernel does not release these
     * from reset in the UART/USB profiles, so the car does it here. */
    HAL_RESETS_RESET &= ~(HAL_RESET_TIMER | HAL_RESET_PWM);
    while ((HAL_RESETS_DONE & (HAL_RESET_TIMER | HAL_RESET_PWM)) !=
           (HAL_RESET_TIMER | HAL_RESET_PWM))
    {
        /* wait for reset release */
    }
    HAL_WATCHDOG_TICK = HAL_WDT_TICK_ENABLE | HAL_XOSC_MHZ;

    dint.intatr = TA_HLNG;
    dint.inthdr = hal_gpio_isr;
    if (tk_def_int(HAL_IO_IRQ_BANK0, &dint) >= E_OK)
    {
        EnableInt(HAL_IO_IRQ_BANK0, HAL_IO_IRQ_PRI);
        gb_irq_ready = true;
    }
    return (gb_irq_ready);
}

uint32_t
hal_gpio_take_edges (uint32_t pin)
{
    uint32_t shift;
    uint32_t bits;
    if ((pin >= HAL_GPIO_COUNT) || (g_cb[pin] != NULL))
    {
        return (0U);
    }
    shift = (pin & 7U) * 4U;
    /* Cast: constant fits uint32_t. */
    bits = (*hal_intr(pin / 8U)) & ((uint32_t)HAL_EDGE_BOTH << shift);
    (*hal_intr(pin / 8U)) =
        bits; /* write-one-clear: only our pin's edge bits */
    return (bits >> shift);
}

uint32_t
hal_time_us (void)
{
    return (HAL_TIMER_RAWL);
}

void
hal_delay_us (uint32_t us_val)
{
    uint32_t start = HAL_TIMER_RAWL;

    while ((HAL_TIMER_RAWL - start) < us_val)
    {
        /* spin */
    }
}

void
hal_gpio_input (uint32_t pin, hal_pull_t pull)
{
    uint32_t pad = HAL_PAD_IE | HAL_PAD_SCHMITT | HAL_PAD_DRIVE_4MA;

    if (HAL_PULL_UP == pull)
    {
        pad |= HAL_PAD_PUE;
    }
    else if (HAL_PULL_DOWN == pull)
    {
        pad |= HAL_PAD_PDE;
    }
    else
    {
        /* no pull */
    }
    HAL_SIO_OE_CLR        = 1UL << pin;
    (*hal_pad(pin))       = pad;
    (*hal_gpio_ctrl(pin)) = HAL_FUNC_SIO;
}

void
hal_gpio_output (uint32_t pin, bool b_level)
{
    hal_gpio_put(pin, b_level);
    (*hal_pad(pin))       = HAL_PAD_IE | HAL_PAD_DRIVE_4MA;
    (*hal_gpio_ctrl(pin)) = HAL_FUNC_SIO;
    HAL_SIO_OE_SET        = 1UL << pin;
}

void
hal_gpio_put (uint32_t pin, bool b_level)
{
    if (b_level)
    {
        HAL_SIO_OUT_SET = 1UL << pin;
    }
    else
    {
        HAL_SIO_OUT_CLR = 1UL << pin;
    }
}

bool
hal_gpio_get (uint32_t pin)
{
    return ((HAL_SIO_IN & (1UL << pin)) != 0UL);
}

uint32_t
hal_gpio_get_all (void)
{
    return (HAL_SIO_IN);
}

bool
hal_gpio_irq_attach (uint32_t pin, uint32_t edges, hal_gpio_cb_t p_cb)
{
    UINT     intsts;
    uint32_t reg   = pin / 8U;
    uint32_t shift = (pin % 8U) * 4U;

    if ((!gb_irq_ready) || (pin >= HAL_GPIO_COUNT) || (NULL == p_cb))
    {
        return (false);
    }

    DI(intsts);
    g_cb[pin]              = p_cb;
    (*hal_intr(reg))       = HAL_EDGE_BOTH << shift; /* clear stale */
    (*hal_proc0_inte(reg)) = ((*hal_proc0_inte(reg)) & ~(0xFUL << shift)) |
                             ((edges & HAL_EDGE_BOTH) << shift);
    EI(intsts);
    return (true);
}

void
hal_pwm_init (uint32_t pin, uint32_t div_int, uint32_t top)
{
    uint32_t slice = (pin >> 1U) & 7U;

    (*hal_pwm_div(slice)) = (div_int & 0xFFUL) << 4U; /* 8.4 format */
    (*hal_pwm_top(slice)) = top & 0xFFFFUL;
    hal_pwm_set(pin, 0U);
    (*hal_pwm_csr(slice)) |= HAL_PWM_CSR_EN;
    (*hal_pad(pin))       = HAL_PAD_IE | HAL_PAD_DRIVE_4MA;
    (*hal_gpio_ctrl(pin)) = HAL_FUNC_PWM;
}

void
hal_pwm_set (uint32_t pin, uint32_t level)
{
    uint32_t slice = (pin >> 1U) & 7U;
    UINT     intsts;

    DI(intsts); /* CC holds A and B: RMW protected */
    if ((pin & 1U) != 0U)
    {
        (*hal_pwm_cc(slice)) =
            ((*hal_pwm_cc(slice)) & 0x0000FFFFUL) | ((level & 0xFFFFUL) << 16U);
    }
    else
    {
        (*hal_pwm_cc(slice)) =
            ((*hal_pwm_cc(slice)) & 0xFFFF0000UL) | (level & 0xFFFFUL);
    }
    EI(intsts);
}

void
hal_pwm_release (uint32_t pin, bool b_level)
{
    hal_gpio_output(pin, b_level);
}

/*** end of file ***/
