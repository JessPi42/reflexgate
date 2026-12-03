/*
 * rg_ctl.c - command-line control / inspection for /dev/reflexgate.
 * No root needed (the node is 0666).
 *
 *   rg_ctl stats                         router counters
 *   rg_ctl audit                         edge-triggered authority/safety log
 *   rg_ctl fault ai|pd MODE [us] [pct]   MODE: none jitter hang crash nan diverge
 *   rg_ctl ack                           acknowledge a latched E-stop / collision
 *   rg_ctl reset                         zero counters + audit
 *   rg_ctl probe [n] [deadline_us]       send n nominal frames, one line each
 */
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "rg_protocol.h"
#include "rg_client.h"
#include "rg_plant.h"
#include "rg_time.h"

static void usage(void)
{
    fprintf(stderr,
        "usage: rg_ctl stats | audit | ack | reset\n"
        "       rg_ctl fault ai|pd none|jitter|hang|crash|nan|diverge [param_us] [pct]\n"
        "       rg_ctl probe [count] [deadline_us]\n");
}

static int fail(const char *what, int rc)
{
    fprintf(stderr, "rg_ctl: %s: %s\n", what, strerror(rc));
    return 1;
}

int main(int argc, char **argv)
{
    if (argc < 2) { usage(); return 2; }
    char err[160];
    rg_client_t *c = rg_client_open(err, sizeof err);
    if (!c) { fprintf(stderr, "rg_ctl: %s\n", err); return 1; }
    const char *cmd = argv[1];
    int rc = 0;

    if (strcmp(cmd, "stats") == 0) {
        rg_stats_t s;
        if ((rc = rg_client_stats(c, &s)) != 0) return fail("stats", rc);
        printf("requests        %llu\n", (unsigned long long)s.requests);
        printf("served          AI %llu  PD %llu  SAFE_STOP %llu\n", (unsigned long long)s.served[1],
               (unsigned long long)s.served[2], (unsigned long long)s.served[3]);
        printf("AI faults       timeouts %llu  deaths %llu  envelope %llu  errors %llu  quarantined %llu\n",
               (unsigned long long)s.ai_timeouts, (unsigned long long)s.ai_deaths,
               (unsigned long long)s.ai_envelope, (unsigned long long)s.ai_errors,
               (unsigned long long)s.ai_quarantined);
        printf("PD faults       timeouts %llu  deaths %llu  envelope %llu  errors %llu\n",
               (unsigned long long)s.pd_timeouts, (unsigned long long)s.pd_deaths,
               (unsigned long long)s.pd_envelope, (unsigned long long)s.pd_errors);
        printf("safety stops    %llu   clamped %llu   readmissions %llu\n", (unsigned long long)s.safety_stops,
               (unsigned long long)s.clamped, (unsigned long long)s.readmissions);
        printf("deadline misses %llu   max latency %u us   last %u us\n",
               (unsigned long long)s.deadline_misses, s.max_latency_us, s.last_latency_us);
    } else if (strcmp(cmd, "audit") == 0) {
        rg_audit_t a;
        if ((rc = rg_client_audit(c, &a)) != 0) return fail("audit", rc);
        uint64_t now = rg_now_ns();
        printf("%llu events (newest last, max %d kept)\n", (unsigned long long)a.total, RG_AUDIT_N);
        uint64_t first = a.total > RG_AUDIT_N ? a.total - RG_AUDIT_N : 0;
        for (uint64_t i = first; i < a.total; i++) {
            const rg_audit_entry_t *e = &a.e[i % RG_AUDIT_N];
            printf("  %9.3fs ago  seq %-8u %-10s reason %-14s safety %-15s clamps 0x%02x  %u us\n",
                   (double)(now - e->t_ns) / 1e9, e->seq, rg_tier_name(e->tier), rg_failover_name(e->failover),
                   rg_safety_name(e->safety_fault), e->clamp_flags, e->latency_us);
        }
    } else if (strcmp(cmd, "fault") == 0 && argc >= 4) {
        uint32_t target = strcmp(argv[2], "pd") == 0 ? RG_TARGET_PD : RG_TARGET_AI;
        uint32_t mode = 99;
        for (uint32_t i = 0; i <= RG_FAULT_DIVERGE; i++) if (strcmp(argv[3], rg_fault_name(i)) == 0) mode = i;
        if (mode == 99 || (strcmp(argv[2], "ai") != 0 && strcmp(argv[2], "pd") != 0)) { usage(); return 2; }
        uint32_t param = argc > 4 ? (uint32_t)strtoul(argv[4], NULL, 0) : (mode == RG_FAULT_HANG ? 500000u : 3000u);
        uint32_t p = argc > 5 ? (uint32_t)strtoul(argv[5], NULL, 0) : 30u;
        if ((rc = rg_client_fault(c, target, mode, param, p)) != 0) return fail("fault", rc);
        printf("%s worker fault -> %s (param %u us, pct %u)\n", target == RG_TARGET_AI ? "AI" : "PD",
               rg_fault_name(mode), param, p);
    } else if (strcmp(cmd, "ack") == 0) {
        if ((rc = rg_client_ack(c)) != 0) return fail("ack", rc);
        printf("latched safety fault acknowledged\n");
    } else if (strcmp(cmd, "reset") == 0) {
        if ((rc = rg_client_reset_stats(c)) != 0) return fail("reset", rc);
        printf("counters and audit reset\n");
    } else if (strcmp(cmd, "probe") == 0) {
        int n = argc > 2 ? atoi(argv[2]) : 5;
        uint32_t dl = argc > 3 ? (uint32_t)strtoul(argv[3], NULL, 0) : 1000u;
        rg_plant_t p;
        rg_plant_init(&p);
        for (int i = 0; i < n; i++) {
            rg_request_t rq;
            rg_response_t o;
            memset(&rq, 0, sizeof rq);
            rq.version = RG_PROTOCOL_VERSION;
            rq.seq = (uint32_t)i;
            rq.deadline_us = dl;
            rg_plant_sense(&p, 0.002f, &rq.state);
            uint64_t t0 = rg_now_ns();
            if ((rc = rg_client_submit(c, &rq, &o)) != 0) return fail("submit", rc);
            uint32_t rtt = (uint32_t)((rg_now_ns() - t0) / 1000u);
            printf("seq=%u tier=%s reason=%s safety=%s ai=%s lat_us=%u rtt_us=%u worker_us=%u met=%u "
                   "v=[%+.3f %+.3f] grip=%.1f clamps=0x%02x\n",
                   o.seq, rg_tier_name(o.tier), rg_failover_name(o.failover), rg_safety_name(o.safety_fault),
                   rg_ai_state_name(o.ai_state), o.latency_us, rtt, o.worker_us, o.deadline_met,
                   (double)o.cmd.v[0], (double)o.cmd.v[1], (double)o.cmd.grip_n, o.clamp_flags);
            rg_plant_step(&p, &o.cmd, 0.002f);
            usleep(2000);
        }
    } else {
        usage();
        rc = 2;
    }
    rg_client_close(c);
    return rc;
}
