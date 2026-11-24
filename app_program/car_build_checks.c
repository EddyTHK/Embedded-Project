/** @file car_build_checks.c
 *
 * @brief Compile-time integration checks that need the kernel's own headers.
 *
 * car_pins.h cross-checks itself against BOARD_LED_PIN (sysdef.h) and the
 * I2C driver pin configuration only when those macros are visible, so this
 * file includes them first.  It also pulls in car_atomic.h under the real
 * kernel headers, which stops an SMP=1 build (see car_atomic.h).
 * No code is generated.
 */
#include "car_build_checks.h"
#include <tk/tkernel.h>
#include "../device/i2c/sysdepend/rp2040/i2c_cnf_sysdep.h"
#include "car_pins.h"
#include "car_types.h"
#include "car_atomic.h"
#include "car_config.h"
_Static_assert(TM_CONSOLE_USB_CDC && !TM_CONSOLE_UART,
               "Car encoder GP0/GP1 require CONSOLE=usb_cdc CRASH_REPORT=0");
_Static_assert(CNF_TIMER_PERIOD <= CAR_PERIOD_LINE_MS,
               "Kernel tick must support the recovered line period");
_Static_assert(CAR_PRI_RADIO_SERVICE == CYW43_TASK_PRIORITY,
               "Radio priority must match the service build setting");

/* The kernel radio service must sit below every control task. */
_Static_assert(CAR_PRI_RADIO_SERVICE > CAR_PRI_OBSTACLE_HANDLE,
               "radio service would pre-empt a control task");
_Static_assert(CAR_PRI_WIFI_TELEMETRY > CAR_PRI_RADIO_SERVICE,
               "Wi-Fi app task must be the lowest-priority car task");

#ifndef DEVCNF_I2C0_SDA_PIN
#error "DEVCNF_I2C0_SDA_PIN not visible - car_pins.h cross-check did not run"
#endif

/*** end of file ***/
