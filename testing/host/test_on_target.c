/* Runs the on-target subsystem checks (app_program/subsystemN/subsystemN_test.c,
 * test IDs S1-U.. to S5-U..) on the PC, exactly as the TEST=1 firmware image
 * would at power-up, so they can be checked without flashing the car.
 * Built with APP_TEST=1 and the kernel/monitor stubs; never part of the
 * firmware.  Exit code 0 only if every [TEST] line is PASS.
 *
 *   ./test_on_target          all subsystems
 *   ./test_on_target 3        only subsystem 3
 */
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <tk/tkernel.h>
#include <tm/tmonitor.h>

void subsystem1_test(void);
void subsystem2_test(void);
void subsystem3_test(void);
void subsystem4_test(void);
void subsystem5_test(void);

static int g_pass, g_fail;

INT
tm_printf (UB const * p_format, ...)
{
    char line[256];
    va_list args;

    va_start(args, p_format);
    (void)vsnprintf(line, sizeof line, (char const *)p_format, args);
    va_end(args);
    fputs(line, stdout);
    if (strstr(line, "[TEST]") != NULL && strstr(line, " SUMMARY ") == NULL)
    {
        if (strstr(line, " PASS ") != NULL) { g_pass++; }
        else { g_fail++; }
    }
    return 0;
}

int
main (int argc, char ** argv)
{
    static void (* const tests[5])(void) =
        { subsystem1_test, subsystem2_test, subsystem3_test, subsystem4_test, subsystem5_test };
    int only = (argc > 1) ? atoi(argv[1]) : 0;
    int n;

    for (n = 1; n <= 5; n++)
    {
        if ((only == 0) || (only == n)) { tests[n - 1](); }
    }
    printf("\non-target checks (run on PC): %d passed, %d failed\n", g_pass, g_fail);
    return (g_fail == 0 && g_pass > 0) ? 0 : 1;
}
