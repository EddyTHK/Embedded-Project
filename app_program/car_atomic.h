/** @file car_atomic.h
 *
 * @brief Race-free access to packed 32-bit words shared between tasks, or
 *        between an ISR and a task (Change Requirement 1, final paragraph).
 *
 * Why this is needed
 *   Packing several fields into one word turns every field update into a
 *   read-modify-write (load, mask, OR, store).  If a higher-priority task or
 *   an ISR updates a different field of the same word between the load and
 *   the store, its update is silently lost.
 *
 * How it is solved (VERIFIED against the Cortex-M0+ architecture)
 *   - An aligned 32-bit LDR or STR is single-copy atomic, so a plain whole-
 *     word read or write needs no protection (car_atomic_read/write).
 *   - The Cortex-M0+ has no LDREX/STREX, so RMW sequences are protected by
 *     masking interrupts for the few instructions involved using ÂµT-Kernel's
 *     DI()/EI().  Masking interrupts also prevents a task switch, so this one
 *     mechanism covers task-task and ISR-task sharing on a single core.
 *     Masked duration has not been measured on this migrated build;
 *     instruction counts are not a worst-case timing guarantee.
 *
 * Constraint: this file is valid for the SINGLE-CORE build (SMP=0), which is
 * the project's selected configuration.  Under SMP=1, DI() masks only the
 * local core, so the build is stopped deliberately rather than allowing a
 * silent cross-core race.
 */
#ifndef CAR_ATOMIC_H
#define CAR_ATOMIC_H

#include <stdint.h>

#if defined(CNF_SMP) && (CNF_SMP != 0)
#error "car_atomic.h assumes SMP=0. A dual-core build needs a hardware \
spinlock (not 0-2, which the kernel reserves) around each RMW."
#endif

#ifdef CAR_HOST_TEST
/* Host unit tests: single-threaded, so the critical section is empty. */
typedef uint32_t car_irq_state_t;

static inline car_irq_state_t
car_crit_enter (void)
{
    return (0U);
}

static inline void
car_crit_exit (car_irq_state_t state)
{
    (void)state; /* nothing to restore on the host */
}
#else
#include <tk/tkernel.h>
typedef UW car_irq_state_t; /* DI() stores disint() result (UW) */

/* Mask interrupts; returns the previous state for car_crit_exit(). */
static inline car_irq_state_t
car_crit_enter (void)
{
    car_irq_state_t state;

    DI(state);
    return (state);
}

/* Restore the interrupt state saved by car_crit_enter(). */
static inline void
car_crit_exit (car_irq_state_t state)
{
    EI(state);
}
#endif

/** Whole-word read: atomic on its own (aligned 32-bit LDR). */
static inline uint32_t
car_atomic_read (volatile uint32_t const * p_word)
{
    return (*p_word);
}

/** Whole-word write: atomic on its own (aligned 32-bit STR). */
static inline void
car_atomic_write (volatile uint32_t * p_word, uint32_t value)
{
    *p_word = value;
}

/** Atomically OR bits into the word (e.g. raise fault flags). */
static inline void
car_atomic_set_bits (volatile uint32_t * p_word, uint32_t bits)
{
    car_irq_state_t state;

    state = car_crit_enter();
    *p_word |= bits;
    car_crit_exit(state);
}

/** Atomically clear bits in the word. */
static inline void
car_atomic_clear_bits (volatile uint32_t * p_word, uint32_t bits)
{
    car_irq_state_t state;

    state = car_crit_enter();
    *p_word &= ~bits;
    car_crit_exit(state);
}

/**
 * Atomically replace one field.  @p mask is the already-shifted field mask;
 * @p value is the unshifted field value.  Bits of @p value outside the field
 * are discarded, so an out-of-range value can never corrupt a neighbour.
 */
static inline void
car_atomic_write_field (volatile uint32_t * p_word, uint32_t mask,
                        uint32_t shift, uint32_t value)
{
    car_irq_state_t state;
    uint32_t        field = (value << shift) & mask;

    state   = car_crit_enter();
    *p_word = (*p_word & ~mask) | field;
    car_crit_exit(state);
}

/** Read one field (a single atomic load, then mask and shift). */
static inline uint32_t
car_atomic_read_field (volatile uint32_t const * p_word, uint32_t mask,
                       uint32_t shift)
{
    return ((*p_word & mask) >> shift);
}

#endif /* CAR_ATOMIC_H */

/*** end of file ***/
