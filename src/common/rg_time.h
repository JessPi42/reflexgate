/* rg_time.h - CLOCK_MONOTONIC helpers (POSIX; identical on QNX 8.0 and Linux). */
#ifndef RG_TIME_H
#define RG_TIME_H
#include <stdint.h>
#include <time.h>

static inline uint64_t rg_now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

static inline void rg_ns_to_ts(uint64_t ns, struct timespec *ts)
{
    ts->tv_sec  = (time_t)(ns / 1000000000ull);
    ts->tv_nsec = (long)(ns % 1000000000ull);
}

/* Sleep until an absolute CLOCK_MONOTONIC time (drift-free periodic loops). */
static inline void rg_sleep_until(uint64_t t_ns)
{
    struct timespec ts;
    rg_ns_to_ts(t_ns, &ts);
    while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL) != 0) { /* EINTR */ }
}

static inline void rg_sleep_us(uint32_t us)
{
    rg_sleep_until(rg_now_ns() + (uint64_t)us * 1000ull);
}

/* Tiny deterministic PRNG (xorshift32) - no libc rand() state sharing. */
static inline uint32_t rg_xorshift32(uint32_t *s)
{
    uint32_t x = *s ? *s : 0x9E3779B9u;
    x ^= x << 13; x ^= x >> 17; x ^= x << 5;
    *s = x;
    return x;
}
#endif
