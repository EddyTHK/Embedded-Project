/** @file drv_gpio.c
 *
 * @brief Register-level GPIO, GPIO-IRQ, PWM and timer access (see hal.h).
 */
#include <tk/tkernel.h>
#include "drv_gpio.h"

/* ---------------- Register map (VERIFIED, Pico SDK hardware_regs) ------- */
#define REG32(addr)            (*(volatile uint32_t *)(addr))

#define HAL_RESETS_BASE        (0x4000C000UL)
#define HAL_RESETS_RESET       REG32(HAL_RESETS_BASE + 0x0UL)
#define HAL_RESETS_DONE        REG32(HAL_RESETS_BASE + 0x8UL)
#define HAL_RESET_PWM          (1UL << 14)
#define HAL_RESET_TIMER        (1UL << 21)

#define HAL_IO_BANK0           (0x40014000UL)
#define HAL_GPIO_CTRL(p)       REG32(HAL_IO_BANK0 + 0x004UL + ((p) * 8UL))
#define HAL_INTR(r)            REG32(HAL_IO_BANK0 + 0x0F0UL + ((r) * 4UL))
#define HAL_PROC0_INTE(r)      REG32(HAL_IO_BANK0 + 0x100UL + ((r) * 4UL))
#define HAL_PROC0_INTS(r)      REG32(HAL_IO_BANK0 + 0x120UL + ((r) * 4UL))
#define HAL_FUNC_PWM           (4UL)
#define HAL_FUNC_SIO           (5UL)

#define HAL_PADS_BANK0         (0x4001C000UL)
#define HAL_PAD(p)             REG32(HAL_PADS_BANK0 + 0x04UL + ((p) * 4UL))
#define HAL_PAD_OD             (1UL << 7)
#define HAL_PAD_IE             (1UL << 6)
#define HAL_PAD_DRIVE_4MA      (1UL << 4)
#define HAL_PAD_PUE            (1UL << 3)
#define HAL_PAD_PDE            (1UL << 2)
#define HAL_PAD_SCHMITT        (1UL << 1)

#define HAL_SIO_BASE           (0xD0000000UL)
#define HAL_SIO_IN             REG32(HAL_SIO_BASE + 0x004UL)
#define HAL_SIO_OUT_SET        REG32(HAL_SIO_BASE + 0x014UL)
#define HAL_SIO_OUT_CLR        REG32(HAL_SIO_BASE + 0x018UL)
#define HAL_SIO_OE_SET         REG32(HAL_SIO_BASE + 0x024UL)
#define HAL_SIO_OE_CLR         REG32(HAL_SIO_BASE + 0x028UL)

#define HAL_PWM_BASE           (0x40050000UL)
#define HAL_PWM_CSR(s)         REG32(HAL_PWM_BASE + 0x00UL + ((s) * 0x14UL))
#define HAL_PWM_DIV(s)         REG32(HAL_PWM_BASE + 0x04UL + ((s) * 0x14UL))
#define HAL_PWM_CC(s)          REG32(HAL_PWM_BASE + 0x0CUL + ((s) * 0x14UL))
#define HAL_PWM_TOP(s)         REG32(HAL_PWM_BASE + 0x10UL + ((s) * 0x14UL))
#define HAL_PWM_CSR_EN         (1UL << 0)

#define HAL_TIMER_RAWL         REG32(0x40054028UL)
#define HAL_WATCHDOG_TICK      REG32(0x4005802CUL)
#define HAL_WDT_TICK_ENABLE    (1UL << 9)
#define HAL_XOSC_MHZ           (12UL)       /* clk_ref = XOSC (cpu_clock.c) */

#define HAL_IO_IRQ_BANK0       (13U)        /* intctrl.h */
#define HAL_IO_IRQ_PRI         (1)          /* above SysTick (3)            */
#define HAL_GPIO_COUNT         (30U)

static hal_gpio_cb_t g_cb[HAL_GPIO_COUNT];
static bool          g_irq_ready = false;

/* -------------------------------------------------------------------------
 * GPIO interrupt dispatcher: one ISR for the whole bank, fans out by pin.
 * Edge flags are acknowledged by writing them back to INTR (write-1-clear).
 * ---------------------------------------------------------------------- */
static void
hal_gpio_isr (UINT intno)
{
    uint32_t now = HAL_TIMER_RAWL;
    uint32_t reg;

    (void)intno;
    for (reg = 0U; reg < 4U; reg++)
    {
        uint32_t ints = HAL_PROC0_INTS(reg);

        while (ints != 0U)
        {
            uint32_t bit   = (uint32_t)__builtin_ctz(ints);
            uint32_t pin   = (reg * 8U) + (bit / 4U);
            uint32_t mask  = 0xFUL << ((bit / 4U) * 4U);
            uint32_t edges = (ints & mask) >> ((bit / 4U) * 4U);

            HAL_INTR(reg) = ints & mask;            /* ack edge events   */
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
        g_irq_ready = true;
    }
    return (g_irq_ready);
}

uint32_t
hal_time_us (void)
{
    return (HAL_TIMER_RAWL);
}

void
hal_delay_us (uint32_t us)
{
    uint32_t start = HAL_TIMER_RAWL;

    while ((HAL_TIMER_RAWL - start) < us)
    {
        /* spin */
    }
}

void
hal_gpio_input (uint32_t pin, hal_pull_t pull)
{
    uint32_t pad = HAL_PAD_IE | HAL_PAD_SCHMITT | HAL_PAD_DRIVE_4MA;

    if (pull == HAL_PULL_UP)
    {
        pad |= HAL_PAD_PUE;
    }
    else if (pull == HAL_PULL_DOWN)
    {
        pad |= HAL_PAD_PDE;
    }
    else
    {
        /* no pull */
    }
    HAL_SIO_OE_CLR     = 1UL << pin;
    HAL_PAD(pin)       = pad;
    HAL_GPIO_CTRL(pin) = HAL_FUNC_SIO;
}

void
hal_gpio_output (uint32_t pin, bool level)
{
    hal_gpio_put(pin, level);
    HAL_PAD(pin)       = HAL_PAD_IE | HAL_PAD_DRIVE_4MA;
    HAL_GPIO_CTRL(pin) = HAL_FUNC_SIO;
    HAL_SIO_OE_SET     = 1UL << pin;
}

void
hal_gpio_put (uint32_t pin, bool level)
{
    if (level)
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
hal_gpio_irq_attach (uint32_t pin, uint32_t edges, hal_gpio_cb_t cb)
{
    UINT     intsts;
    uint32_t reg   = pin / 8U;
    uint32_t shift = (pin % 8U) * 4U;

    if ((!g_irq_ready) || (pin >= HAL_GPIO_COUNT) || (cb == NULL))
    {
        return (false);
    }

    DI(intsts);
    g_cb[pin] = cb;
    HAL_INTR(reg) = HAL_EDGE_BOTH << shift;                 /* clear stale */
    HAL_PROC0_INTE(reg) = (HAL_PROC0_INTE(reg) & ~(0xFUL << shift)) |
                          ((edges & HAL_EDGE_BOTH) << shift);
    EI(intsts);
    return (true);
}

void
hal_pwm_init (uint32_t pin, uint32_t div_int, uint32_t top)
{
    uint32_t slice = (pin >> 1U) & 7U;

    HAL_PWM_DIV(slice) = (div_int & 0xFFUL) << 4U;          /* 8.4 format */
    HAL_PWM_TOP(slice) = top & 0xFFFFUL;
    hal_pwm_set(pin, 0U);
    HAL_PWM_CSR(slice) |= HAL_PWM_CSR_EN;
    HAL_PAD(pin)       = HAL_PAD_IE | HAL_PAD_DRIVE_4MA;
    HAL_GPIO_CTRL(pin) = HAL_FUNC_PWM;
}

void
hal_pwm_set (uint32_t pin, uint32_t level)
{
    uint32_t slice = (pin >> 1U) & 7U;
    UINT     intsts;

    DI(intsts);                       /* CC holds A and B: RMW protected */
    if ((pin & 1U) != 0U)
    {
        HAL_PWM_CC(slice) = (HAL_PWM_CC(slice) & 0x0000FFFFUL) |
                            ((level & 0xFFFFUL) << 16U);
    }
    else
    {
        HAL_PWM_CC(slice) = (HAL_PWM_CC(slice) & 0xFFFF0000UL) |
                            (level & 0xFFFFUL);
    }
    EI(intsts);
}

void
hal_pwm_release (uint32_t pin, bool level)
{
    hal_gpio_output(pin, level);
}

/*** end of file ***/