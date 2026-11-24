/* CR1 "before" telemetry encoder, built only for the timing comparison.
 * It formats the same FR17 JSON object that test_foundation.c measures for
 * the size comparison (worst-case values), with newlib-nano snprintf as a
 * plain firmware would.  Never part of the car firmware. */
#include <stdio.h>
#include <stdint.h>
#include <errno.h>
#include <sys/types.h>

int legacy_telemetry_json(char * buf, int len);

int
legacy_telemetry_json (char * buf, int len)
{
    return snprintf(buf, (size_t)len,
        "{\"timestamp\":%lu,\"robot_state\":\"%s\",\"left_motor_speed\":%d,"
        "\"right_motor_speed\":%d,\"left_encoder_count\":%ld,"
        "\"right_encoder_count\":%ld,\"line_status\":\"%s\","
        "\"hump_peak\":%.1f,\"obstacle_distance\":%.1f}",
        (unsigned long)16777215UL, "OBSTACLE_BYPASS", -1024, -1024,
        (long)-2000000, (long)-2000000, "LEFT_OF_LINE", 254.0, 400.0);
}

/* Minimal heap for newlib's float formatting (dtoa allocates). */
extern char __heap_start[], __heap_end[];
static char * s_brk = __heap_start;
void * _sbrk(ptrdiff_t incr);
void *
_sbrk (ptrdiff_t incr)
{
    char * prev = s_brk;
    if ((s_brk + incr) > __heap_end) { errno = ENOMEM; return (void *)-1; }
    s_brk += incr;
    return prev;
}
