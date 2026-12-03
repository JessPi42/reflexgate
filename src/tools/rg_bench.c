/*
 * rg_bench.c - high-precision real-time benchmark for /dev/reflexgate.
 *
 * A periodic control task (clock_nanosleep TIMER_ABSTIME) submits realistic
 * closed-loop arm frames while N background threads burn every CPU.
 *   default (RT)  control thread SCHED_FIFO -H prio, load threads SCHED_FIFO
 *                 -L prio (lower), memory locked: the QNX way
 *   --naive (-N)  everything at the default policy/priority, no mlockall:
 *                 what you get if you ignore the RTOS
 *
 * Reports p50 / p90 / p99 / p99.9 / max (us) for three clocks:
 *   router   service time measured inside reflexgate_d
 *   rtt      devctl() round trip seen by the client
 *   release  scheduled release -> response (wake-up jitter + rtt): what a
 *            control loop actually experiences
 * plus deadline-miss rate and the authority mix. -f injects an AI fault so
 * you can benchmark the failover path itself (e.g. -f hang: every request
 * pays the AI timeout and is served by PD - still inside the deadline).
 *
 * usage: rg_bench [-N] [-n iters] [-p period_us] [-d deadline_us] [-t load_threads]
 *                 [-L load_prio] [-H hi_prio] [-f none|jitter|hang|crash|nan|diverge]
 *                 [-w warmup] [-o samples.csv]
 */
#include <errno.h>
#include <pthread.h>
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "rg_protocol.h"
#include "rg_client.h"
#include "rg_plant.h"
#include "rg_time.h"
#include "rg_rt.h"

static volatile int      g_stop;
static volatile uint64_t g_sink;

static void *spin(void *arg)
{
    (void)arg;
    uint64_t x = 1;
    while (!g_stop) x = x * 6364136223846793005ull + 1442695040888963407ull;
    g_sink = x;
    return NULL;
}

static int cmp_u32(const void *a, const void *b)
{
    uint32_t x = *(const uint32_t *)a, y = *(const uint32_t *)b;
    return (x > y) - (x < y);
}

static uint32_t pct(const uint32_t *s, size_t n, double p)
{
    if (n == 0) return 0;
    size_t i = (size_t)(p * (double)(n - 1) + 0.5);
    return s[i];
}

static void row(const char *name, uint32_t *v, size_t n)
{
    qsort(v, n, sizeof v[0], cmp_u32);
    printf("  %-16s %7u %7u %7u %7u %7u\n", name, pct(v, n, 0.50), pct(v, n, 0.90),
           pct(v, n, 0.99), pct(v, n, 0.999), n ? v[n - 1] : 0);
}

static uint32_t parse_fault(const char *s)
{
    static const char *n[] = { "none", "jitter", "hang", "crash", "nan", "diverge" };
    for (uint32_t i = 0; i < 6; i++) if (strcmp(s, n[i]) == 0) return i;
    fprintf(stderr, "unknown fault '%s'\n", s);
    exit(2);
}

int main(int argc, char **argv)
{
    int naive = 0, nload = -1, lo_prio = 5, hi_prio = 45, opt;
    size_t iters = 10000, warmup = 200;
    uint32_t period_us = 1000, deadline_us = 1000, fault = RG_FAULT_NONE;
    const char *csv = NULL;

    while ((opt = getopt(argc, argv, "Nn:p:d:t:L:H:f:w:o:h")) != -1) {
        switch (opt) {
        case 'N': naive = 1; break;
        case 'n': iters = strtoul(optarg, NULL, 0); break;
        case 'p': period_us = (uint32_t)strtoul(optarg, NULL, 0); break;
        case 'd': deadline_us = (uint32_t)strtoul(optarg, NULL, 0); break;
        case 't': nload = atoi(optarg); break;
        case 'L': lo_prio = atoi(optarg); break;
        case 'H': hi_prio = atoi(optarg); break;
        case 'f': fault = parse_fault(optarg); break;
        case 'w': warmup = strtoul(optarg, NULL, 0); break;
        case 'o': csv = optarg; break;
        default:
            fprintf(stderr, "usage: %s [-N] [-n iters] [-p period_us] [-d deadline_us] [-t load_threads]\n"
                            "          [-L load_prio] [-H hi_prio] [-f fault] [-w warmup] [-o csv]\n", argv[0]);
            return 2;
        }
    }
    if (iters == 0) iters = 1;
    if (nload < 0) { long nc = sysconf(_SC_NPROCESSORS_ONLN); nload = nc > 0 ? (int)nc : 1; }

    char err[160];
    rg_client_t *cli = rg_client_open(err, sizeof err);
    if (!cli) { fprintf(stderr, "rg_bench: %s\n", err); return 1; }

    if (!naive) {
        int rc = rg_rt_fifo(hi_prio);
        if (rc != 0) fprintf(stderr, "rg_bench: SCHED_FIFO %d refused (%s) - results not RT\n", hi_prio, strerror(rc));
        if (rg_rt_lock() != 0) fprintf(stderr, "rg_bench: mlockall refused (continuing)\n");
    }

    uint32_t *lr = calloc(iters, sizeof *lr), *lt = calloc(iters, sizeof *lt), *le = calloc(iters, sizeof *le);
    uint8_t  *tier = calloc(iters, 1);
    if (!lr || !lt || !le || !tier) { fprintf(stderr, "out of memory\n"); return 1; }

    rg_client_fault(cli, RG_TARGET_PD, RG_FAULT_NONE, 0, 0);
    rg_client_fault(cli, RG_TARGET_AI, fault == RG_FAULT_CRASH ? RG_FAULT_NONE : fault,
                    fault == RG_FAULT_HANG ? 500000u : 3000u, 30);
    rg_client_ack(cli);

    pthread_t *load = calloc((size_t)(nload > 0 ? nload : 1), sizeof *load);
    for (int i = 0; i < nload; i++) {
        if (naive) pthread_create(&load[i], NULL, spin, NULL);
        else       rg_thread_create(&load[i], spin, NULL, SCHED_FIFO, lo_prio);
    }

    rg_plant_t plant;
    rg_plant_init(&plant);
    const float dt = (float)period_us * 1e-6f;
    uint64_t misses_router = 0, misses_e2e = 0, served[RG_N_TIERS] = { 0 }, ipc_err = 0;
    size_t n = 0;
    uint64_t next = rg_now_ns() + 1000000ull;

    for (size_t i = 0; i < iters + warmup; i++) {
        if (i == warmup) {
            rg_client_reset_stats(cli);
            if (fault == RG_FAULT_CRASH) rg_client_fault(cli, RG_TARGET_AI, RG_FAULT_CRASH, 0, 0);
        }
        rg_sleep_until(next);
        rg_request_t rq;
        rg_response_t o;
        memset(&rq, 0, sizeof rq);
        rq.version = RG_PROTOCOL_VERSION;
        rq.seq = (uint32_t)i;
        rq.deadline_us = deadline_us;
        rg_plant_sense(&plant, dt, &rq.state);
        uint64_t t0 = rg_now_ns();
        rq.t_submit_ns = t0;
        int rc = rg_client_submit(cli, &rq, &o);
        uint64_t t1 = rg_now_ns();
        if (rc != 0) { ipc_err++; memset(&o, 0, sizeof o); o.tier = RG_TIER_SAFE_STOP; }
        rg_plant_step(&plant, &o.cmd, dt);
        if (i >= warmup) {
            lr[n] = o.latency_us;
            lt[n] = (uint32_t)((t1 - t0) / 1000u);
            le[n] = (uint32_t)((t1 - next) / 1000u);
            tier[n] = (uint8_t)o.tier;
            if (rc == 0 && !o.deadline_met) misses_router++;
            if (le[n] > deadline_us) misses_e2e++;
            if (o.tier < RG_N_TIERS) served[o.tier]++;
            n++;
        }
        next += (uint64_t)period_us * 1000ull;
        uint64_t now = rg_now_ns();
        if (next < now) next = now;          /* overrun: re-anchor, don't burst */
    }

    g_stop = 1;
    for (int i = 0; i < nload; i++) pthread_join(load[i], NULL);
    rg_client_fault(cli, RG_TARGET_AI, RG_FAULT_NONE, 0, 0);

    if (csv) {
        FILE *f = fopen(csv, "w");
        if (f) {
            fprintf(f, "i,router_us,rtt_us,release_us,tier\n");
            for (size_t i = 0; i < n; i++) fprintf(f, "%zu,%u,%u,%u,%u\n", i, lr[i], lt[i], le[i], tier[i]);
            fclose(f);
        }
    }

    rg_stats_t rs;
    memset(&rs, 0, sizeof rs);
    rg_client_stats(cli, &rs);

    printf("ReflexGate rg_bench   backend %s\n", rg_client_backend());
    printf("  mode %s, %d load thread%s%s\n",
           naive ? "NAIVE (default scheduling, no mlockall)" : "RT (SCHED_FIFO control, mlockall)",
           nload, nload == 1 ? "" : "s", naive ? " at the same priority" : "");
    if (!naive) printf("  priorities: control %d, load %d\n", hi_prio, lo_prio);
    printf("  %zu requests @ %u us period, deadline %u us, AI fault: %s\n",
           n, period_us, deadline_us, rg_fault_name(fault));
    printf("                       p50     p90     p99   p99.9     max   (us)\n");
    row("router service", lr, n);
    row("devctl RTT", lt, n);
    row("release->resp", le, n);
    printf("  deadline misses: router %llu (%.4f%%)   release->response %llu (%.4f%%)   ipc errors %llu\n",
           (unsigned long long)misses_router, 100.0 * (double)misses_router / (double)n,
           (unsigned long long)misses_e2e, 100.0 * (double)misses_e2e / (double)n, (unsigned long long)ipc_err);
    printf("  authority: AI %.2f%%  PD %.2f%%  SAFE_STOP %.2f%%\n",
           100.0 * (double)served[1] / (double)n, 100.0 * (double)served[2] / (double)n,
           100.0 * (double)served[3] / (double)n);
    printf("  router counters: ai_timeouts %llu ai_deaths %llu ai_envelope %llu quarantined %llu readmissions %llu\n",
           (unsigned long long)rs.ai_timeouts, (unsigned long long)rs.ai_deaths, (unsigned long long)rs.ai_envelope,
           (unsigned long long)rs.ai_quarantined, (unsigned long long)rs.readmissions);
    if (csv) printf("  samples written to %s\n", csv);

    free(lr); free(lt); free(le); free(tier); free(load);
    rg_client_close(cli);
    return (ipc_err || misses_router) ? 1 : 0;
}
