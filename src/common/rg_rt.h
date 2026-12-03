/*
 * rg_rt.h - real-time hygiene helpers.
 *   rg_rt_fifo(prio)   SCHED_FIFO for the calling thread (pthread_setschedparam)
 *   rg_rt_lock()       mlockall(MCL_CURRENT|MCL_FUTURE): no page faults on the hot path
 *   rg_pi_mutex_init() PTHREAD_PRIO_INHERIT mutex: a low-priority holder is
 *                      boosted so it cannot block a high-priority control thread
 * Same POSIX calls on QNX 8.0 (proven in qnx-skeleton) and Linux; on Linux
 * without CAP_SYS_NICE the FIFO request fails harmlessly (returns errno).
 */
#ifndef RG_RT_H
#define RG_RT_H
#include <errno.h>
#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>

static inline int rg_rt_fifo(int prio)
{
    struct sched_param sp;
    sp.sched_priority = prio;
    return pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
}

#ifdef __QNX__
#include <sys/neutrino.h>
/*
 * High-resolution timeouts (QNX SDP 8.0).
 * QNX 8.0 is tickless and tick-aligned: an ordinary TimerTimeout() expires on
 * the next logical 1 ms tick boundary after its nominal time, so a 510 us AI
 * timeout really fires at ~1 ms and eats the whole 1 ms control cycle.
 * ClockPeriod() can no longer change the tick at runtime (it fails with
 * ENOTSUP on 8.0; the boot-time procnto -C option replaces it). The 8.0 way to
 * get a precise expiry is timer tolerance: arm TIMER_TOLERANCE = 1 ns on the
 * calling thread right before TimerTimeout(); the kernel then programs the
 * per-core hardware timer for the exact instant. It needs the
 * PROCMGR_AID_HIGH_RESOLUTION_TIMER ability (root has it by default; under
 * secpol grant it with "high_resolution_timer").
 *   rg_rt_hrt_arm()  -> 0 if the next TimerTimeout() will be high-resolution,
 *                       else an errno value (EPERM without the ability).
 */
static inline int rg_rt_hrt_arm(void)
{
    uint64_t tol = 1;   /* ns: anything below the tick size selects an HRT */
    return TimerTimeout(CLOCK_MONOTONIC, TIMER_TOLERANCE, NULL, &tol, NULL) == -1 ? errno : 0;
}
#endif

static inline int rg_rt_lock(void)
{
#ifdef __QNX__
    return mlockall(MCL_CURRENT | MCL_FUTURE) == -1 ? errno : 0;
#else
    /* Linux: MCL_FUTURE under a small RLIMIT_MEMLOCK makes later thread-stack
     * and heap mappings fail, so only pin what is already mapped. */
    return mlockall(MCL_CURRENT) == -1 ? errno : 0;
#endif
}

static inline int rg_pi_mutex_init(pthread_mutex_t *m)
{
    pthread_mutexattr_t a;
    int rc = pthread_mutexattr_init(&a);
    if (rc != 0) return rc;
    rc = pthread_mutexattr_setprotocol(&a, PTHREAD_PRIO_INHERIT);
    if (rc == 0) rc = pthread_mutex_init(m, &a);
    pthread_mutexattr_destroy(&a);
    return rc;
}

/* Spawn a thread with an explicit policy/priority (falls back to default
 * attributes if the RT request is refused, e.g. unprivileged Linux). */
static inline int rg_thread_create(pthread_t *t, void *(*fn)(void *), void *arg,
                                   int policy, int prio)
{
    pthread_attr_t a;
    struct sched_param sp;
    sp.sched_priority = prio;
    pthread_attr_init(&a);
    pthread_attr_setinheritsched(&a, PTHREAD_EXPLICIT_SCHED);
    pthread_attr_setschedpolicy(&a, policy);
    pthread_attr_setschedparam(&a, &sp);
    int rc = pthread_create(t, &a, fn, arg);
    pthread_attr_destroy(&a);
    if (rc != 0)
        rc = pthread_create(t, NULL, fn, arg);
    return rc;
}
#endif
