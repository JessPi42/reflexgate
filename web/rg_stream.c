/*
 * rg_stream.c - ReflexGate live telemetry bridge for the web dashboard.
 *
 * Runs the same closed loop as rg_sim_demo (simulated 2-DOF arm @ 500 Hz,
 * SCHED_FIFO control thread -> devctl(SUBMIT) -> /dev/reflexgate -> verify ->
 * actuate) but, instead of an ANSI screen, prints one JSON object per line on
 * stdout (~20 Hz) and reads one text command per line on stdin.
 *
 * It links against the unmodified ReflexGate client API (rg_client.h):
 *   QNX 8.0 build : rg_client_qnx.c  -> real /dev/reflexgate resource manager
 *   host build    : rg_client_host.c -> in-process router + emulated workers
 * so the dashboard shows exactly what the router decided, on either backend.
 *
 * stdout (NDJSON):  {"type":"hello",...}  {"type":"frame",...}
 *                   {"type":"event",...}  {"type":"reply",...}
 * stdin commands:   fault ai|pd none|jitter|hang|crash|nan|diverge [param_us] [pct]
 *                   hand 0|1|toggle      collision      estop 0|1|toggle
 *                   ack   clear   reset  quit
 *
 * usage: rg_stream [-p period_us] [-d deadline_us] [-P ctl_prio] [-f fps]
 */
#include <errno.h>
#include <math.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "rg_protocol.h"
#include "rg_client.h"
#include "rg_plant.h"
#include "rg_envelope.h"
#include "rg_model.h"
#include "rg_time.h"
#include "rg_rt.h"

#define LAT_N        2048
#define PROBATION_N  50u          /* RG_DEFAULT_PROBATION_N in rg_router.c */
#define MAX_BUCKETS  40

typedef struct {
    pthread_mutex_t lock;                 /* PTHREAD_PRIO_INHERIT */
    rg_plant_t      plant;
    rg_response_t   last;
    rg_arm_state_t  last_state;
    uint32_t        lat_router[LAT_N];
    uint32_t        lat_rtt[LAT_N];
    uint8_t         lat_tier[LAT_N];
    uint64_t        n;
    uint64_t        tiers[RG_N_TIERS];
    uint64_t        misses, violations, ipc_errors, overruns, clamps;
    uint32_t        max_router, max_rtt;
} shared_t;

static shared_t               g;
static rg_client_t           *g_cli;
static volatile sig_atomic_t  g_run = 1;
static uint32_t               g_period_us = 2000, g_deadline_us = 1000;
static uint32_t               g_ai_mode, g_pd_mode;
static uint32_t               g_ai_param, g_pd_param, g_ai_pct, g_pd_pct;
static uint64_t               g_crash_flash_until;   /* "SIGKILL armed" indicator */
static uint64_t               g_crash_flash_tgt;

static void on_sig(int s) { (void)s; g_run = 0; }

/* ------------------------------------------------------------------ control */
static void *control_thread(void *arg)
{
    (void)arg;
    const float dt = (float)g_period_us * 1e-6f;
    uint64_t next = rg_now_ns();
    uint32_t seq = 0;

    while (g_run) {
        next += (uint64_t)g_period_us * 1000ull;
        rg_request_t  rq;
        rg_response_t o;
        memset(&rq, 0, sizeof rq);
        rq.version     = RG_PROTOCOL_VERSION;
        rq.seq         = seq++;
        rq.deadline_us = g_deadline_us;

        pthread_mutex_lock(&g.lock);
        rg_plant_sense(&g.plant, dt, &rq.state);
        pthread_mutex_unlock(&g.lock);

        rq.t_submit_ns = rg_now_ns();
        int rc = rg_client_submit(g_cli, &rq, &o);
        uint32_t rtt = (uint32_t)((rg_now_ns() - rq.t_submit_ns) / 1000u);

        pthread_mutex_lock(&g.lock);
        if (rc != 0) {                       /* router unreachable: stop locally */
            memset(&o, 0, sizeof o);
            o.tier = RG_TIER_SAFE_STOP;
            o.safety_fault = RG_SF_BOTH_TIERS_FAIL;
            rg_env_safe_stop(&rq.state, &o.cmd);
            g.ipc_errors++;
        }
        if (rg_env_verify(&rq.state, &o.cmd, o.tier == RG_TIER_SAFE_STOP) != 0)
            g.violations++;
        rg_plant_step(&g.plant, &o.cmd, dt);
        g.last = o;
        g.last_state = rq.state;
        g.lat_router[g.n % LAT_N] = o.latency_us;
        g.lat_rtt[g.n % LAT_N]    = rtt;
        g.lat_tier[g.n % LAT_N]   = (uint8_t)o.tier;
        g.n++;
        if (o.tier < RG_N_TIERS) g.tiers[o.tier]++;
        if (rc == 0 && !o.deadline_met) g.misses++;
        if (o.clamp_flags & ~RG_CLAMP_STOP) g.clamps++;
        if (o.latency_us > g.max_router) g.max_router = o.latency_us;
        if (rtt > g.max_rtt) g.max_rtt = rtt;
        pthread_mutex_unlock(&g.lock);

        uint64_t now = rg_now_ns();
        if (now > next) {
            pthread_mutex_lock(&g.lock); g.overruns++; pthread_mutex_unlock(&g.lock);
            next = now;
        } else {
            rg_sleep_until(next);
        }
    }
    return NULL;
}

/* ------------------------------------------------------------------ output */
static pthread_mutex_t out_lock = PTHREAD_MUTEX_INITIALIZER;
typedef struct { char *b; size_t n, cap; } sb_t;

static void sb_printf(sb_t *s, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
static void sb_printf(sb_t *s, const char *fmt, ...)
{
    for (;;) {
        va_list ap;
        va_start(ap, fmt);
        int k = vsnprintf(s->b + s->n, s->cap - s->n, fmt, ap);
        va_end(ap);
        if (k < 0) return;
        if ((size_t)k < s->cap - s->n) { s->n += (size_t)k; return; }
        size_t nc = s->cap * 2 + (size_t)k + 1;
        char *nb = realloc(s->b, nc);
        if (!nb) return;
        s->b = nb; s->cap = nc;
    }
}

static void emit_line(const char *line)
{
    pthread_mutex_lock(&out_lock);
    fputs(line, stdout);
    fputc('\n', stdout);
    fflush(stdout);
    pthread_mutex_unlock(&out_lock);
}

static void reply(const char *cmd, int ok, const char *msg)
{
    char b[256];
    snprintf(b, sizeof b, "{\"type\":\"reply\",\"cmd\":\"%s\",\"ok\":%s,\"msg\":\"%s\"}",
             cmd, ok ? "true" : "false", msg);
    emit_line(b);
}

static double fnum(double v) { return isfinite(v) ? v : 0.0; }

static int cmp_u32(const void *a, const void *b)
{
    uint32_t x = *(const uint32_t *)a, y = *(const uint32_t *)b;
    return (x > y) - (x < y);
}

static void pcts(const uint32_t *ring, uint64_t n, uint32_t *p50, uint32_t *p99)
{
    static uint32_t tmp[LAT_N];
    size_t k = n < LAT_N ? (size_t)n : LAT_N;
    if (k == 0) { *p50 = *p99 = 0; return; }
    memcpy(tmp, ring, k * sizeof tmp[0]);
    qsort(tmp, k, sizeof tmp[0], cmp_u32);
    *p50 = tmp[(k - 1) / 2];
    *p99 = tmp[(size_t)((double)(k - 1) * 0.99)];
}

static void put_buckets(sb_t *s, const uint32_t *ring, const uint8_t *tier_ring,
                        uint64_t from, uint64_t to, const char *key, int as_tier)
{
    uint64_t cnt = to - from;
    if (cnt > LAT_N) { from = to - LAT_N; cnt = LAT_N; }
    uint64_t nb = cnt < MAX_BUCKETS ? cnt : MAX_BUCKETS;
    sb_printf(s, "\"%s\":[", key);
    for (uint64_t b = 0; b < nb; b++) {
        uint64_t lo = from + b * cnt / nb, hi = from + (b + 1) * cnt / nb;
        uint32_t m = 0;
        for (uint64_t i = lo; i < hi; i++) {
            uint32_t v = as_tier ? tier_ring[i % LAT_N] : ring[i % LAT_N];
            if (v > m) m = v;
        }
        sb_printf(s, "%s%u", b ? "," : "", m);
    }
    sb_printf(s, "]");
}

static uint64_t g_emit_from;       /* next latency sample index to publish */
static uint64_t g_audit_seen;

static void emit_frame(sb_t *s)
{
    rg_stats_t rs;
    memset(&rs, 0, sizeof rs);
    rg_client_stats(g_cli, &rs);

    pthread_mutex_lock(&g.lock);
    const rg_plant_t *p = &g.plant;
    const rg_response_t *o = &g.last;
    const rg_arm_state_t *st = &g.last_state;
    float ex, ey;
    rg_plant_ee(p, &ex, &ey);
    float elx = RG_L1 * cosf(p->q[0]), ely = RG_L1 * sinf(p->q[0]);
    uint32_t p50, p99, r50, r99;
    pcts(g.lat_router, g.n, &p50, &p99);
    pcts(g.lat_rtt, g.n, &r50, &r99);
    const uint64_t now = rg_now_ns();

    s->n = 0;
    sb_printf(s, "{\"type\":\"frame\",\"t\":%.3f,\"n\":%llu,\"hz\":%u,\"deadline_us\":%u,",
              (double)p->t, (unsigned long long)g.n, 1000000u / g_period_us, g_deadline_us);
    sb_printf(s, "\"arm\":{\"q\":[%.4f,%.4f],\"dq\":[%.3f,%.3f],\"tau\":[%.2f,%.2f],"
                 "\"ee\":[%.4f,%.4f],\"elbow\":[%.4f,%.4f],\"target\":[%.4f,%.4f],"
                 "\"hand\":[%.4f,%.4f],\"hand_phase\":%.3f,\"obstacle\":%.4f,"
                 "\"grip\":%.2f,\"estop\":%d,\"hand_in\":%d,\"collision\":%d,\"err\":%.4f},",
              fnum(p->q[0]), fnum(p->q[1]), fnum(p->dq[0]), fnum(p->dq[1]),
              fnum(p->tau[0]), fnum(p->tau[1]), fnum(ex), fnum(ey), fnum(elx), fnum(ely),
              fnum(p->target[0]), fnum(p->target[1]), fnum(p->hand[0]), fnum(p->hand[1]),
              fnum(p->hand_phase), fnum(st->obstacle_m), fnum(p->grip_n), p->estop, p->hand_in,
              p->collision_s > 0.0f, fnum(rg_plant_tracking_err(p)));
    sb_printf(s, "\"cmd\":{\"v\":[%.3f,%.3f],\"grip\":%.2f},\"proposed\":{\"v\":[%.3f,%.3f],\"grip\":%.2f},",
              fnum(o->cmd.v[0]), fnum(o->cmd.v[1]), fnum(o->cmd.grip_n),
              fnum(o->proposed.v[0]), fnum(o->proposed.v[1]), fnum(o->proposed.grip_n));
    sb_printf(s, "\"tier\":%u,\"tier_name\":\"%s\",\"failover\":\"%s\",\"safety\":\"%s\",\"clamp\":%u,"
                 "\"ai_state\":\"%s\",\"ai_state_id\":%u,\"probation\":%u,\"probation_n\":%u,\"latched\":%u,"
                 "\"worker_us\":%u,",
              o->tier, rg_tier_name(o->tier), rg_failover_name(o->failover),
              rg_safety_name(o->safety_fault), o->clamp_flags, rg_ai_state_name(o->ai_state),
              o->ai_state, o->ai_probation, PROBATION_N, o->latched, o->worker_us);

    uint64_t from = g_emit_from > g.n ? 0 : g_emit_from;
    sb_printf(s, "\"lat\":{");
    put_buckets(s, g.lat_router, g.lat_tier, from, g.n, "router", 0); sb_printf(s, ",");
    put_buckets(s, g.lat_rtt, g.lat_tier, from, g.n, "rtt", 0);       sb_printf(s, ",");
    put_buckets(s, g.lat_router, g.lat_tier, from, g.n, "tier", 1);
    sb_printf(s, ",\"last\":%u,\"p50\":%u,\"p99\":%u,\"max\":%u,\"rtt_p50\":%u,\"rtt_p99\":%u,\"rtt_max\":%u},",
              o->latency_us, p50, p99, g.max_router, r50, r99, g.max_rtt);
    g_emit_from = g.n;

    sb_printf(s, "\"counters\":{\"misses\":%llu,\"violations\":%llu,\"ipc_errors\":%llu,\"overruns\":%llu,"
                 "\"clamps\":%llu,\"tiers\":[%llu,%llu,%llu,%llu]},",
              (unsigned long long)g.misses, (unsigned long long)g.violations,
              (unsigned long long)g.ipc_errors, (unsigned long long)g.overruns,
              (unsigned long long)g.clamps, (unsigned long long)g.tiers[0],
              (unsigned long long)g.tiers[1], (unsigned long long)g.tiers[2],
              (unsigned long long)g.tiers[3]);
    pthread_mutex_unlock(&g.lock);

    sb_printf(s, "\"router\":{\"requests\":%llu,\"ai_timeouts\":%llu,\"ai_deaths\":%llu,\"ai_envelope\":%llu,"
                 "\"ai_errors\":%llu,\"ai_quarantined\":%llu,\"pd_timeouts\":%llu,\"pd_deaths\":%llu,"
                 "\"safety_stops\":%llu,\"readmissions\":%llu,\"deadline_misses\":%llu,\"max_us\":%u},",
              (unsigned long long)rs.requests, (unsigned long long)rs.ai_timeouts,
              (unsigned long long)rs.ai_deaths, (unsigned long long)rs.ai_envelope,
              (unsigned long long)rs.ai_errors, (unsigned long long)rs.ai_quarantined,
              (unsigned long long)rs.pd_timeouts, (unsigned long long)rs.pd_deaths,
              (unsigned long long)rs.safety_stops, (unsigned long long)rs.readmissions,
              (unsigned long long)rs.deadline_misses, rs.max_latency_us);
    sb_printf(s, "\"faults\":{\"ai\":\"%s\",\"pd\":\"%s\",\"kill_armed\":\"%s\"},",
              rg_fault_name(g_ai_mode), rg_fault_name(g_pd_mode),
              now < g_crash_flash_until ? (g_crash_flash_tgt == RG_TARGET_AI ? "ai" : "pd") : "");
    sb_printf(s, "\"backend\":\"%s\"}", rg_client_backend());
    emit_line(s->b);

    /* edge-triggered router audit -> events */
    rg_audit_t a;
    if (rg_client_audit(g_cli, &a) == 0) {
        if (a.total < g_audit_seen) g_audit_seen = 0;           /* stats reset */
        uint64_t first = a.total > RG_AUDIT_N ? a.total - RG_AUDIT_N : 0;
        if (g_audit_seen < first) g_audit_seen = first;
        for (uint64_t i = g_audit_seen; i < a.total; i++) {
            const rg_audit_entry_t *e = &a.e[i % RG_AUDIT_N];
            char b[320];
            snprintf(b, sizeof b,
                     "{\"type\":\"event\",\"id\":%llu,\"seq\":%u,\"tier\":%u,\"tier_name\":\"%s\","
                     "\"failover\":\"%s\",\"safety\":\"%s\",\"latency_us\":%u,\"t\":%.3f}",
                     (unsigned long long)i, e->seq, e->tier, rg_tier_name(e->tier),
                     rg_failover_name(e->failover), rg_safety_name(e->safety_fault), e->latency_us,
                     (double)e->seq * (double)g_period_us * 1e-6);
            emit_line(b);
        }
        g_audit_seen = a.total;
    }
}

/* ------------------------------------------------------------------ commands */
static int mode_parse(const char *s, uint32_t *m)
{
    static const char *n[] = { "none", "jitter", "hang", "crash", "nan", "diverge" };
    for (uint32_t i = 0; i < 6; i++) if (strcmp(s, n[i]) == 0) { *m = i; return 0; }
    return -1;
}

static void set_fault(uint32_t target, uint32_t mode, uint32_t param_us, uint32_t pct)
{
    int rc = rg_client_fault(g_cli, target, mode, param_us, pct);
    if (rc != 0) { reply("fault", 0, strerror(rc)); return; }
    if (mode == RG_FAULT_CRASH) {                         /* one-shot in the router */
        g_crash_flash_until = rg_now_ns() + 3000000000ull;
        g_crash_flash_tgt = target;
    } else if (target == RG_TARGET_AI) { g_ai_mode = mode; g_ai_param = param_us; g_ai_pct = pct; }
    else                               { g_pd_mode = mode; g_pd_param = param_us; g_pd_pct = pct; }
    reply("fault", 1, "ok");
}

static void clear_all(void)
{
    rg_client_fault(g_cli, RG_TARGET_AI, RG_FAULT_NONE, 0, 0);
    rg_client_fault(g_cli, RG_TARGET_PD, RG_FAULT_NONE, 0, 0);
    g_ai_mode = g_pd_mode = RG_FAULT_NONE;
    pthread_mutex_lock(&g.lock);
    g.plant.hand_in = 0; g.plant.estop = 0; g.plant.collision_s = 0.0f;
    pthread_mutex_unlock(&g.lock);
    rg_client_ack(g_cli);
    reply("clear", 1, "all faults cleared, latch acknowledged");
}

static void handle_line(char *line)
{
    char *save = NULL;
    char *cmd = strtok_r(line, " \t\r\n", &save);
    if (!cmd) return;
    char *a1 = strtok_r(NULL, " \t\r\n", &save);
    char *a2 = strtok_r(NULL, " \t\r\n", &save);
    char *a3 = strtok_r(NULL, " \t\r\n", &save);
    char *a4 = strtok_r(NULL, " \t\r\n", &save);

    if (!strcmp(cmd, "fault") && a1 && a2) {
        uint32_t tgt, mode;
        if (!strcmp(a1, "ai")) tgt = RG_TARGET_AI; else if (!strcmp(a1, "pd")) tgt = RG_TARGET_PD;
        else { reply("fault", 0, "target must be ai|pd"); return; }
        if (mode_parse(a2, &mode) != 0) { reply("fault", 0, "bad mode"); return; }
        uint32_t param = a3 ? (uint32_t)strtoul(a3, NULL, 0) : 0;
        uint32_t pct = a4 ? (uint32_t)strtoul(a4, NULL, 0) : 0;
        if (mode == RG_FAULT_HANG && param == 0) param = 500000;
        if (mode == RG_FAULT_JITTER && param == 0) { param = 3000; pct = pct ? pct : 30; }
        set_fault(tgt, mode, param, pct);
    } else if (!strcmp(cmd, "hand")) {
        pthread_mutex_lock(&g.lock);
        if (a1 && !strcmp(a1, "1")) g.plant.hand_in = 1;
        else if (a1 && !strcmp(a1, "0")) g.plant.hand_in = 0;
        else g.plant.hand_in = !g.plant.hand_in;
        pthread_mutex_unlock(&g.lock);
        reply("hand", 1, "ok");
    } else if (!strcmp(cmd, "collision")) {
        pthread_mutex_lock(&g.lock); g.plant.collision_s = 0.3f; pthread_mutex_unlock(&g.lock);
        reply("collision", 1, "18 N*m torque spike on joint 1");
    } else if (!strcmp(cmd, "estop")) {
        pthread_mutex_lock(&g.lock);
        if (a1 && !strcmp(a1, "1")) g.plant.estop = 1;
        else if (a1 && !strcmp(a1, "0")) g.plant.estop = 0;
        else g.plant.estop = !g.plant.estop;
        pthread_mutex_unlock(&g.lock);
        reply("estop", 1, "ok");
    } else if (!strcmp(cmd, "ack")) {
        rg_client_ack(g_cli);
        reply("ack", 1, "operator acknowledged latched fault");
    } else if (!strcmp(cmd, "clear")) {
        clear_all();
    } else if (!strcmp(cmd, "reset")) {
        rg_client_reset_stats(g_cli);
        pthread_mutex_lock(&g.lock);
        memset(g.tiers, 0, sizeof g.tiers);
        g.misses = g.violations = g.ipc_errors = g.overruns = g.clamps = 0;
        g.max_router = g.max_rtt = 0;
        g.n = 0; g_emit_from = 0;
        pthread_mutex_unlock(&g.lock);
        g_audit_seen = 0;
        reply("reset", 1, "statistics reset");
    } else if (!strcmp(cmd, "quit")) {
        g_run = 0;
    } else {
        reply(cmd, 0, "unknown command");
    }
}

int main(int argc, char **argv)
{
    int opt, prio = 40, fps = 20;
    while ((opt = getopt(argc, argv, "p:d:P:f:h")) != -1) {
        switch (opt) {
        case 'p': g_period_us = (uint32_t)strtoul(optarg, NULL, 0); break;
        case 'd': g_deadline_us = (uint32_t)strtoul(optarg, NULL, 0); break;
        case 'P': prio = atoi(optarg); break;
        case 'f': fps = atoi(optarg); break;
        default:
            fprintf(stderr, "usage: %s [-p period_us] [-d deadline_us] [-P ctl_prio] [-f fps]\n", argv[0]);
            return 2;
        }
    }
    if (g_period_us < 500) g_period_us = 500;
    if (fps < 1 || fps > 60) fps = 20;

    struct sigaction sa;
    memset(&sa, 0, sizeof sa);
    sa.sa_handler = on_sig;
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);
    signal(SIGPIPE, SIG_IGN);

    char err[200];
    g_cli = rg_client_open(err, sizeof err);
    if (!g_cli) {
        fprintf(stderr, "rg_stream: %s\n", err);
        char b[300];
        snprintf(b, sizeof b, "{\"type\":\"fatal\",\"error\":\"%s\"}", "cannot open /dev/reflexgate (is reflexgate_d running?)");
        emit_line(b);
        return 1;
    }
    rg_pi_mutex_init(&g.lock);
    rg_plant_init(&g.plant);
    rg_rt_lock();

    pthread_t ctl;
    if (rg_thread_create(&ctl, control_thread, NULL, SCHED_FIFO, prio) != 0) {
        fprintf(stderr, "rg_stream: cannot start control thread\n");
        return 1;
    }
    {
        char b[320];
        snprintf(b, sizeof b, "{\"type\":\"hello\",\"product\":\"ReflexGate\",\"backend\":\"%s\",\"hz\":%u,"
                              "\"deadline_us\":%u,\"probation_n\":%u,\"fps\":%d}",
                 rg_client_backend(), 1000000u / g_period_us, g_deadline_us, PROBATION_N, fps);
        emit_line(b);
    }

    sb_t sb = { malloc(8192), 0, 8192 };
    char inbuf[512];
    size_t inlen = 0;
    const uint64_t frame_ns = 1000000000ull / (uint64_t)fps;
    uint64_t next_frame = rg_now_ns();
    int stdin_open = 1;

    while (g_run) {
        uint64_t now = rg_now_ns();
        int wait_ms = next_frame > now ? (int)((next_frame - now) / 1000000ull) + 1 : 0;
        struct pollfd pf = { STDIN_FILENO, POLLIN, 0 };
        int pr = stdin_open ? poll(&pf, 1, wait_ms) : (usleep((useconds_t)wait_ms * 1000u), 0);
        if (pr > 0 && (pf.revents & (POLLIN | POLLHUP))) {
            ssize_t k = read(STDIN_FILENO, inbuf + inlen, sizeof inbuf - 1 - inlen);
            if (k <= 0) { stdin_open = 0; g_run = 0; break; }   /* parent went away */
            inlen += (size_t)k;
            char *nl;
            inbuf[inlen] = '\0';
            while ((nl = memchr(inbuf, '\n', inlen)) != NULL) {
                *nl = '\0';
                handle_line(inbuf);
                size_t used = (size_t)(nl - inbuf) + 1;
                memmove(inbuf, inbuf + used, inlen - used);
                inlen -= used;
                inbuf[inlen] = '\0';
            }
            if (inlen >= sizeof inbuf - 1) inlen = 0;
        }
        if (rg_now_ns() >= next_frame) {
            emit_frame(&sb);
            next_frame += frame_ns;
            if (rg_now_ns() > next_frame + frame_ns) next_frame = rg_now_ns();
        }
    }
    g_run = 0;
    pthread_join(ctl, NULL);
    clear_all();
    rg_client_close(g_cli);
    free(sb.b);
    return 0;
}
