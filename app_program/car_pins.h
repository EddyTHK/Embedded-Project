/** @file car_pins.h
 *
 * @brief Single source of truth for every GPIO used by the CSC12 robot car.
 *
 * Values are VERIFIED against the approved Design Review pin table (Section 2)
 * and the Cytron Robo Pico datasheet Rev 1.0.  Each subsystem must include
 * this header instead of writing pin numbers locally.  The static assertions
 * at the bottom stop the build if two subsystems claim the same pin, if a pin
 * collides with the CYW43439 radio, or if it disagrees with the kernel's own
 * board configuration (liveness LED, I2C driver pins).
 */
#ifndef CAR_PINS_H
#define CAR_PINS_H

/* ---------------- Buddy 2: motors (Robo Pico on-board driver) ------------ */
/* Truth table (datasheet Table 3): A=H,B=L fwd; A=L,B=H rev; L/L brake;    */
/* H/H coast.  PWM max 20 kHz.  GP8/9 = PWM4 A/B, GP10/11 = PWM5 A/B.        */
#define CAR_PIN_MOTOR_L_A        (8U)
#define CAR_PIN_MOTOR_L_B        (9U)
#define CAR_PIN_MOTOR_R_A        (10U)
#define CAR_PIN_MOTOR_R_B        (11U)

/* ---------------- Buddy 2: quadrature wheel encoders --------------------- */
/* Encoder connector PH2.0-6P: pin2 = phase A, pin3 = phase B, 3V3 supply.   */
#define CAR_PIN_ENC_L_A          (7U)    /* Grove 7 */
#define CAR_PIN_ENC_L_B          (28U)   /* Grove 7 - see VBAT note below   */
#define CAR_PIN_ENC_R_A          (0U)    /* Grove 1 - UART0 TX in template  */
#define CAR_PIN_ENC_R_B          (1U)    /* Grove 1 - UART0 RX in template  */

/* ---------------- Buddy 3: IR sensors (comparator DOUT, digital) --------- */
/* LINE_1 is logical LEFT and LINE_2 is logical RIGHT. User's 2026-10-29
 * placement order (white, left black, right black) reported 00, 01, 10
 * with the previous assignment. Swap the logical inputs, not motor outputs.
 * Physical mapping must be confirmed with the rebuilt image. */
#define CAR_PIN_IR_LINE_1        (4U)    /* LEFT: Grove 3 */
#define CAR_PIN_IR_LINE_2        (2U)    /* RIGHT: Grove 2 */
#define CAR_PIN_IR_BARCODE       (27U)   /* Grove 6 */

/* ---------------- Buddy 4: LSM303DLHC on I2C0 ---------------------------- */
#define CAR_PIN_IMU_SDA          (16U)   /* Grove 4 */
#define CAR_PIN_IMU_SCL          (17U)   /* Grove 4 */

/* ---------------- Buddy 5: HC-SR04 and scan servo ------------------------ */
#define CAR_PIN_US_TRIG          (26U)   /* Grove 5, plain GPIO output      */
#define CAR_PIN_US_ECHO          (6U)    /* Grove 5, GPIO input + edge IRQ  */
/* PROVISIONAL: the design review lists the servo as "GP12-GP15, exact port
 * to confirm".  Servo header 1 (GP12, PWM6 A) is chosen; change here only. */
#define CAR_PIN_SERVO            (12U)

/* ---------------- Board resources (Robo Pico) ---------------------------- */
#define CAR_PIN_BUTTON_1         (20U)   /* on-board, active low            */
#define CAR_PIN_BUTTON_2         (21U)   /* on-board, active low            */
#define CAR_PIN_BUZZER           (22U)
#define CAR_PIN_NEOPIXEL         (18U)
#define CAR_PIN_LIVENESS_LED     (3U)    /* Grove 2 status LED, see sysdef.h */

/* ---------------- Reserved by the Pico W radio (never use) --------------- */
#define CAR_PIN_RADIO_WL_ON      (23U)
#define CAR_PIN_RADIO_WL_D       (24U)
#define CAR_PIN_RADIO_WL_CS      (25U)
#define CAR_PIN_RADIO_WL_CLK     (29U)

/* Bit mask helper used only by the compile-time checks below. */
#define CAR_PIN_BIT(pin)         (1UL << (pin))

#define CAR_PINS_RADIO_MASK      (CAR_PIN_BIT(CAR_PIN_RADIO_WL_ON) |          \
                                  CAR_PIN_BIT(CAR_PIN_RADIO_WL_D)  |          \
                                  CAR_PIN_BIT(CAR_PIN_RADIO_WL_CS) |          \
                                  CAR_PIN_BIT(CAR_PIN_RADIO_WL_CLK))

#define CAR_PINS_CLAIMED_MASK    (CAR_PIN_BIT(CAR_PIN_MOTOR_L_A)  |           \
                                  CAR_PIN_BIT(CAR_PIN_MOTOR_L_B)  |           \
                                  CAR_PIN_BIT(CAR_PIN_MOTOR_R_A)  |           \
                                  CAR_PIN_BIT(CAR_PIN_MOTOR_R_B)  |           \
                                  CAR_PIN_BIT(CAR_PIN_ENC_L_A)    |           \
                                  CAR_PIN_BIT(CAR_PIN_ENC_L_B)    |           \
                                  CAR_PIN_BIT(CAR_PIN_ENC_R_A)    |           \
                                  CAR_PIN_BIT(CAR_PIN_ENC_R_B)    |           \
                                  CAR_PIN_BIT(CAR_PIN_IR_LINE_1)  |           \
                                  CAR_PIN_BIT(CAR_PIN_IR_LINE_2)  |           \
                                  CAR_PIN_BIT(CAR_PIN_IR_BARCODE) |           \
                                  CAR_PIN_BIT(CAR_PIN_IMU_SDA)    |           \
                                  CAR_PIN_BIT(CAR_PIN_IMU_SCL)    |           \
                                  CAR_PIN_BIT(CAR_PIN_US_TRIG)    |           \
                                  CAR_PIN_BIT(CAR_PIN_US_ECHO)    |           \
                                  CAR_PIN_BIT(CAR_PIN_SERVO)      |           \
                                  CAR_PIN_BIT(CAR_PIN_BUTTON_1)   |           \
                                  CAR_PIN_BIT(CAR_PIN_BUTTON_2)   |           \
                                  CAR_PIN_BIT(CAR_PIN_BUZZER)     |           \
                                  CAR_PIN_BIT(CAR_PIN_NEOPIXEL)   |           \
                                  CAR_PIN_BIT(CAR_PIN_LIVENESS_LED))

/* Number of entries in CAR_PINS_CLAIMED_MASK (keep in step with the list).
 * A duplicate pin makes the popcount smaller than this count.              */
#define CAR_PINS_LISTED_COUNT    (21U)

_Static_assert(__builtin_popcountl(CAR_PINS_CLAIMED_MASK) ==
               (int)CAR_PINS_LISTED_COUNT,
               "car_pins.h: two signals are assigned to the same GPIO");

_Static_assert((CAR_PINS_CLAIMED_MASK & CAR_PINS_RADIO_MASK) == 0UL,
               "car_pins.h: a signal uses a pin reserved by the CYW43439");

/* Cross-check against the kernel/driver configuration, when visible. */
#ifdef BOARD_LED_PIN
_Static_assert(BOARD_LED_PIN == CAR_PIN_LIVENESS_LED,
               "sysdef.h BOARD_LED_PIN disagrees with car_pins.h");
#endif

#ifdef DEVCNF_I2C0_SDA_PIN
_Static_assert((DEVCNF_I2C0_SDA_PIN == CAR_PIN_IMU_SDA) &&
               (DEVCNF_I2C0_SCL_PIN == CAR_PIN_IMU_SCL),
               "i2c_cnf_sysdep.h I2C0 pins disagree with car_pins.h");
#endif

/* RP2040 hardware rule: I2C0 SDA/SCL exist only on GPIO = 0/1 mod 4. */
_Static_assert(((CAR_PIN_IMU_SDA % 4U) == 0U) && ((CAR_PIN_IMU_SCL % 4U) == 1U),
               "IMU pins cannot be routed to I2C0");

/* Motor PWM pins must be an A/B pair of one slice: GPIO 2n / 2n+1. */
_Static_assert(((CAR_PIN_MOTOR_L_A % 2U) == 0U) &&
               (CAR_PIN_MOTOR_L_B == (CAR_PIN_MOTOR_L_A + 1U)) &&
               ((CAR_PIN_MOTOR_R_A % 2U) == 0U) &&
               (CAR_PIN_MOTOR_R_B == (CAR_PIN_MOTOR_R_A + 1U)),
               "motor inputs must be the A/B outputs of one PWM slice");

/* Servo shares no PWM slice with the motors (slice = (gpio >> 1) & 7). */
_Static_assert((((CAR_PIN_SERVO >> 1U) & 7U) != ((CAR_PIN_MOTOR_L_A >> 1U) & 7U)) &&
               (((CAR_PIN_SERVO >> 1U) & 7U) != ((CAR_PIN_MOTOR_R_A >> 1U) & 7U)),
               "servo PWM slice collides with a motor slice");

#endif /* CAR_PINS_H */

/*** end of file ***/