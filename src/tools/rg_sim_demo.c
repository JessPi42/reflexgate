/*
 * rg_sim_demo.c - ReflexGate live demo: a simulated 2-DOF surgical arm
 * closed around /dev/reflexgate at 500 Hz, with an ANSI dashboard and live
 * fault injection. Built for a < 3 minute screen recording.
 *
 *   rg_sim_demo                 interactive dashboard (keys below)
 *   rg_sim_demo -s              scripted 9-scene walkthrough (hands-free video)
 *   rg_sim_demo -H -s           headless scripted run, prints a verdict (CI)
 *   rg_sim_demo -H -T 10        headless nominal run for 10 s
 *
 *   options: -p period_us (2000)  -d deadline_us (1000)  -P ctl_prio (40)
 *            -f fps (15)  -A ascii-only glyphs  -C no arm canvas (< 160 cols)
 *            -T seconds   (full dashboard needs a terminal of at least 160x36)
 *
 * Threads:
 *   control  SCHED_FIFO ctl_prio, clock_nanosleep(TIMER_ABSTIME) 500 Hz:
 *            sense plant -> devctl(SUBMIT) -> verify -> actuate plant
 *   ui       normal priority: keyboard, fault injection, rendering
 * They share one snapshot guarded by a PTHREAD_PRIO_INHERIT mutex, so the
 * low-priority renderer holding the lock can never stall the control loop
 * for longer than its (tiny) critical section: no priority inversion.
 *
 * The plant runs an INDEPENDENT envelope monitor (rg_env_verify) on every
 * command it receives; the "UNSAFE CMDS APPLIED" counter must stay at 0.
 */
#include <errno.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <unistd.h>
#include <math.h>

#include "rg_protocol.h"
#include "rg_client.h"
#include "rg_plant.h"
#include "rg_envelope.h"
#include "rg_model.h"
#include "rg_time.h"
#include "rg_rt.h"

#define LAT_N 2048

typedef struct {
    pthread_mutex_t lock;              /* PTHREAD_PRIO_INHERIT */
    rg_plant_t      plant;
    rg_response_t   last;
    rg_arm_state_t  last_state;
    uint32_t        lat_router[LAT_N];
    uint32_t        lat_rtt[LAT_N];
    uint64_t        n;                 /* cycles completed */
    uint64_t        tiers[RG_N_TIERS];
    uint64_t        misses, violations, ipc_errors, overruns, clamps;
    uint32_t        max_router, max_rtt, last_rtt;
} shared_t;

static shared_t           g;
static rg_client_t       *g_cli;
static volatile sig_atomic_t g_run = 1;
static uint32_t           g_period_us = 2000, g_deadline_us = 1000;
static int                g_ascii, g_headless, g_nocanvas;
static uint64_t           g_t_start;

/* UI-side fault bookkeeping (what WE injected; the router enforces it) */
static uint32_t g_ai_mode, g_pd_mode;
static char     g_caption[160];
static char     g_toast[96];
static uint64_t g_toast_until;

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
        g.lat_rtt[g.n % LAT_N] = rtt;
        g.n++;
        if (o.tier < RG_N_TIERS) g.tiers[o.tier]++;
        if (rc == 0 && !o.deadline_met) g.misses++;
        if (o.clamp_flags & ~RG_CLAMP_STOP) g.clamps++;
        if (o.latency_us > g.max_router) g.max_router = o.latency_us;
        if (rtt > g.max_rtt) g.max_rtt = rtt;
        g.last_rtt = rtt;
        pthread_mutex_unlock(&g.lock);

        uint64_t now = rg_now_ns();
        if (now > next) {                    /* overrun: re-anchor, never burst */
            pthread_mutex_lock(&g.lock); g.overruns++; pthread_mutex_unlock(&g.lock);
            next = now;
        } else {
            rg_sleep_until(next);
        }
    }
    return NULL;
}

/* ------------------------------------------------------------------ actions */
static void toast(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(g_toast, sizeof g_toast, fmt, ap);
    va_end(ap);
    g_toast_until = rg_now_ns() + 2500000000ull;
}

static void set_fault(uint32_t target, uint32_t mode, uint32_t param_us, uint32_t pct)
{
    int rc = rg_client_fault(g_cli, target, mode, param_us, pct);
    if (rc != 0) { toast("fault injection refused: %s", strerror(rc)); return; }
    if (target == RG_TARGET_AI) g_ai_mode = mode; else g_pd_mode = mode;
}

static void toggle_fault(uint32_t target, uint32_t mode, uint32_t param_us, uint32_t pct)
{
    uint32_t cur = target == RG_TARGET_AI ? g_ai_mode : g_pd_mode;
    set_fault(target, cur == mode ? RG_FAULT_NONE : mode, param_us, pct);
}

static void clear_all(void)
{
    set_fault(RG_TARGET_AI, RG_FAULT_NONE, 0, 0);
    set_fault(RG_TARGET_PD, RG_FAULT_NONE, 0, 0);
    pthread_mutex_lock(&g.lock);
    g.plant.hand_in = 0; g.plant.estop = 0; g.plant.collision_s = 0.0f;
    pthread_mutex_unlock(&g.lock);
    rg_client_ack(g_cli);
}

static void handle_key(int c)
{
    switch (c) {
    case 'a': toggle_fault(RG_TARGET_AI, RG_FAULT_JITTER, 3000, 30); break;
    case 'h': toggle_fault(RG_TARGET_AI, RG_FAULT_HANG, 500000, 0); break;
    case 'c': set_fault(RG_TARGET_AI, RG_FAULT_CRASH, 0, 0); toast("AI worker: SIGKILL on next request"); break;
    case 'n': toggle_fault(RG_TARGET_AI, RG_FAULT_NAN, 0, 0); break;
    case 'd': toggle_fault(RG_TARGET_AI, RG_FAULT_DIVERGE, 0, 0); break;
    case 'p': toggle_fault(RG_TARGET_PD, RG_FAULT_HANG, 500000, 0); break;
    case 'k': set_fault(RG_TARGET_PD, RG_FAULT_CRASH, 0, 0); toast("PD worker: SIGKILL on next request"); break;
    case 'o': pthread_mutex_lock(&g.lock); g.plant.hand_in = !g.plant.hand_in; pthread_mutex_unlock(&g.lock); break;
    case 't': pthread_mutex_lock(&g.lock); g.plant.collision_s = 0.3f; pthread_mutex_unlock(&g.lock);
              toast("collision: 18 N*m torque spike on joint 1"); break;
    case 'e': pthread_mutex_lock(&g.lock); g.plant.estop = !g.plant.estop; pthread_mutex_unlock(&g.lock); break;
    case 'r': rg_client_ack(g_cli); toast("operator acknowledged latched fault"); break;
    case 'x': clear_all(); toast("all faults cleared"); break;
    case 'z': rg_client_reset_stats(g_cli);
              pthread_mutex_lock(&g.lock);
              memset(g.tiers, 0, sizeof g.tiers);
              g.misses = g.violations = g.ipc_errors = g.overruns = g.clamps = 0;
              g.max_router = g.max_rtt = 0;
              pthread_mutex_unlock(&g.lock);
              toast("statistics reset"); break;
    case 'q': case 27: g_run = 0; break;
    default: break;
    }
}

/* ------------------------------------------------------------------ script */
typedef struct { float t; const char *key; const char *caption; } scene_t;

static const scene_t SCRIPT[] = {
    {  0.0f, "",  "Scene 1/9  Nominal: int8 neural policy drives a suturing figure-8 at 500 Hz" },
    { 10.0f, "a", "Scene 2/9  AI inference jitter: 3 ms latency spikes on 30% of calls" },
    { 20.0f, "a", "" },
    { 20.1f, "c", "Scene 3/9  The AI process crashes (SIGKILL) mid-procedure" },
    { 28.0f, "d", "Scene 4/9  AI restarted but emits divergent garbage (adversarial / OOD)" },
    { 36.0f, "p", "Scene 5/9  ...and the PD backup hangs too: Tier-3 safe-stop, on time" },
    { 42.0f, "x", "Scene 6/9  Faults cleared: AI re-earns authority (quarantine > probation > active)" },
    { 52.0f, "o", "Scene 7/9  A hand enters the cell: speed & separation monitoring, protective stop" },
    { 60.0f, "o", "" },
    { 64.0f, "t", "Scene 8/9  Collision torque spike: latched stop until the operator acknowledges" },
    { 69.0f, "r", "" },
    { 72.0f, "e", "Scene 9/9  E-stop pressed: workers bypassed, latched" },
    { 76.0f, "e", "" },
    { 78.0f, "r", "Done: zero unsafe commands applied (deadline misses: see the counter)" },
};
#define SCRIPT_END 84.0f

static void run_script(float t, size_t *idx)
{
    while (*idx < sizeof SCRIPT / sizeof SCRIPT[0] && t >= SCRIPT[*idx].t) {
        const scene_t *s = &SCRIPT[*idx];
        for (const char *k = s->key; *k; k++) handle_key(*k);
        if (s->caption[0]) {
            snprintf(g_caption, sizeof g_caption, "%s", s->caption);
            if (g_headless) printf("[%5.1fs] %s\n", (double)t, s->caption);
        }
        (*idx)++;
    }
}

/* ------------------------------------------------------------------ render */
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

#define RST   "\033[0m"
#define BOLD  "\033[1m"
#define DIM   "\033[2m"
#define RED   "\033[31m"
#define GRN   "\033[32m"
#define YEL   "\033[33m"
#define BLU   "\033[34m"
#define MAG   "\033[35m"
#define CYN   "\033[36m"
#define WHT   "\033[37m"

static const char *tier_color(uint32_t t)
{
    return t == RG_TIER_AI ? GRN : t == RG_TIER_PD ? YEL : RED;
}
static const char *tier_badge(uint32_t t)
{
    return t == RG_TIER_AI ? "\033[1;30;42m" : t == RG_TIER_PD ? "\033[1;30;43m" : "\033[1;37;41m";
}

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

static void bar(sb_t *s, double frac, int w, const char *color)
{
    int f = (int)(frac * w + 0.5);
    sb_printf(s, "%s", color);
    for (int i = 0; i < w; i++) sb_printf(s, "%s", i < f ? (g_ascii ? "#" : "\u2588") : (g_ascii ? "." : "\u2591"));
    sb_printf(s, RST);
}

/* ASCII arm canvas */
#define CW 56
#define CH 25
static const float CX0 = -0.12f, CX1 = 0.76f, CY0 = -0.36f, CY1 = 0.42f;
typedef struct { char ch[CH][CW]; const char *col[CH][CW]; } canvas_t;

static void cplot(canvas_t *c, float x, float y, char ch, const char *col)
{
    int cx = (int)((x - CX0) / (CX1 - CX0) * (CW - 1) + 0.5f);
    int cy = (int)((CY1 - y) / (CY1 - CY0) * (CH - 1) + 0.5f);
    if (cx < 0 || cx >= CW || cy < 0 || cy >= CH) return;
    c->ch[cy][cx] = ch; c->col[cy][cx] = col;
}

static void cline(canvas_t *c, float x0, float y0, float x1, float y1, char ch, const char *col)
{
    float len = hypotf(x1 - x0, y1 - y0);
    int n = (int)(len / 0.008f) + 1;
    for (int i = 0; i <= n; i++) {
        float t = (float)i / (float)n;
        cplot(c, x0 + (x1 - x0) * t, y0 + (y1 - y0) * t, ch, col);
    }
}

static void draw_canvas(canvas_t *c, const rg_plant_t *p, uint32_t tier, float obst)
{
    memset(c->ch, ' ', sizeof c->ch);
    for (int y = 0; y < CH; y++) for (int x = 0; x < CW; x++) c->col[y][x] = RST;
    for (int i = 0; i < 90; i++) {                       /* reach envelope */
        float a = (float)i / 90.0f * 2.0f * (float)M_PI;
        cplot(c, (RG_L1 + RG_L2) * cosf(a), (RG_L1 + RG_L2) * sinf(a), '.', DIM BLU);
    }
    for (int i = 0; i < RG_TRAIL_N; i++)                  /* tool-tip trail */
        cplot(c, p->trail[i][0], p->trail[i][1], ':', DIM CYN);
    cplot(c, p->target[0], p->target[1], 'X', BOLD CYN);
    float ex, ey, tx, ty;
    rg_elbow(p->q, &ex, &ey);
    rg_fk(p->q, &tx, &ty);
    const char *tc = tier_color(tier);
    cline(c, 0.0f, 0.0f, ex, ey, '#', tc);
    cline(c, ex, ey, tx, ty, '=', tc);
    cplot(c, 0.0f, 0.0f, 'O', BOLD WHT);
    cplot(c, ex, ey, 'o', BOLD WHT);
    cplot(c, tx, ty, '@', BOLD WHT);
    const char *hc = obst < RG_PROX_STOP ? BOLD RED : obst < RG_PROX_SLOW ? BOLD YEL : GRN;
    if (p->hand_phase > 0.01f) {
        cplot(c, p->hand[0], p->hand[1], 'H', hc);
        cplot(c, p->hand[0] + 0.03f, p->hand[1] + 0.05f, 'H', hc);
    }
}

static void render(sb_t *s)
{
    shared_t snap;
    pthread_mutex_lock(&g.lock);
    memcpy(&snap, &g, sizeof snap);          /* short critical section */
    pthread_mutex_unlock(&g.lock);

    rg_audit_t audit;
    memset(&audit, 0, sizeof audit);
    rg_client_audit(g_cli, &audit);

    const rg_response_t *o = &snap.last;
    const rg_arm_state_t *st = &snap.last_state;
    const rg_plant_t *p = &snap.plant;
    uint32_t r50, r99, t50, t99;
    pcts(snap.lat_router, snap.n, &r50, &r99);
    pcts(snap.lat_rtt, snap.n, &t50, &t99);
    uint64_t total = snap.tiers[1] + snap.tiers[2] + snap.tiers[3];
    double tsec = (double)(rg_now_ns() - g_t_start) / 1e9;
    float ex, ey;
    rg_fk(p->q, &ex, &ey);
    const char *deg = g_ascii ? "deg" : "\u00b0";
    int row = 1;
#define LINE(...) do { sb_printf(s, "\033[%d;1H", row++); sb_printf(s, __VA_ARGS__); sb_printf(s, "\033[K"); } while (0)

    s->n = 0;
    sb_printf(s, "\033[H");
    LINE("\033[1;37;44m  REFLEXGATE  |  deadline-bounded AI safety shield for surgical & cobot arms  |  QNX 8.0  " RST);
    LINE(DIM " backend %s   t=%7.1f s   %u Hz   deadline %u us   cycles %llu" RST,
         rg_client_backend(), tsec, 1000000u / g_period_us, g_deadline_us, (unsigned long long)snap.n);
    LINE(" ");
    LINE(" AUTHORITY  %s  %-12s " RST "   AI policy: %s%s" RST "%s",
         tier_badge(o->tier), rg_tier_name(o->tier),
         o->ai_state == RG_AI_ACTIVE ? GRN : o->ai_state == RG_AI_PROBATION ? YEL : RED,
         rg_ai_state_name(o->ai_state),
         o->ai_state == RG_AI_PROBATION ? "  (earning trust)" : "");
    LINE(" reason     %-16s safety fault: %s%s(0x%02x)" RST "%s",
         rg_failover_name(o->failover), o->safety_fault ? BOLD RED : GRN,
         rg_safety_name(o->safety_fault), o->safety_fault,
         o->latched ? BOLD RED "  LATCHED - press r to ack" RST : "");
    LINE(" ");
    LINE(" LATENCY router   now %5u us   p50 %5u   p99 %5u   max %5u", o->latency_us, r50, r99, snap.max_router);
    LINE(" LATENCY e2e RTT  now %5u us   p50 %5u   p99 %5u   max %5u", snap.last_rtt, t50, t99, snap.max_rtt);
    LINE(" DEADLINE MISSES  %s%llu" RST " / %llu      UNSAFE CMDS APPLIED  %s%llu" RST "      IPC errors %llu",
         snap.misses ? BOLD RED : BOLD GRN, (unsigned long long)snap.misses, (unsigned long long)snap.n,
         snap.violations ? BOLD RED : BOLD GRN, (unsigned long long)snap.violations,
         (unsigned long long)snap.ipc_errors);
    LINE(" ");
    for (uint32_t t = RG_TIER_AI; t <= RG_TIER_SAFE_STOP; t++) {
        double fr = total ? (double)snap.tiers[t] / (double)total : 0.0;
        sb_printf(s, "\033[%d;1H %s %-10s ", row++, t == RG_TIER_AI ? "TIER MIX" : "        ", rg_tier_name(t));
        bar(s, fr, 30, tier_color(t));
        sb_printf(s, " %5.1f%%  %llu\033[K", fr * 100.0, (unsigned long long)snap.tiers[t]);
    }
    LINE(" ");
    LINE(" ARM    q1 %+7.1f%s  q2 %+7.1f%s    dq %+5.2f %+5.2f rad/s",
         (double)(p->q[0] * 180.0f / (float)M_PI), deg, (double)(p->q[1] * 180.0f / (float)M_PI), deg,
         (double)p->dq[0], (double)p->dq[1]);
    LINE("        tau %s%+6.2f %+6.2f" RST " N*m (limit %.0f)    grip %5.1f N (req %.0f)",
         (fabsf(p->tau[0]) > RG_TAU_MAX || fabsf(p->tau[1]) > RG_TAU_MAX) ? BOLD RED : "",
         (double)p->tau[0], (double)p->tau[1], (double)RG_TAU_MAX, (double)p->grip_n, (double)p->grip_req_n);
    LINE("        tool tip (%.3f, %.3f) m   tracking error %s%5.1f mm" RST,
         (double)ex, (double)ey, rg_plant_tracking_err(p) > 0.03f ? YEL : GRN,
         (double)(rg_plant_tracking_err(p) * 1000.0f));
    {
        float d = st->obstacle_m;
        if (d < RG_PROX_STOP)
            LINE(" HUMAN  %5.3f m  " BOLD "\033[37;41m PROTECTIVE STOP " RST, (double)d);
        else if (d < RG_PROX_SLOW)
            LINE(" HUMAN  %5.3f m  " BOLD "\033[30;43m SLOW %3.0f%% " RST, (double)d,
                 (double)((d - RG_PROX_STOP) / (RG_PROX_SLOW - RG_PROX_STOP) * 100.0f));
        else
            LINE(" HUMAN  %5.3f m  " GRN "clear" RST, (double)d);
    }
    LINE(" CMD    proposed v=(%+5.2f, %+5.2f) rad/s  grip %5.1f N  [%s]",
         (double)o->proposed.v[0], (double)o->proposed.v[1], (double)o->proposed.grip_n, rg_tier_name(o->tier));
    LINE("        final    v=(%+5.2f, %+5.2f) rad/s  grip %5.1f N  clamps:%s%s%s%s%s%s%s",
         (double)o->cmd.v[0], (double)o->cmd.v[1], (double)o->cmd.grip_n,
         o->clamp_flags & RG_CLAMP_VEL ? YEL " VEL" RST : "", o->clamp_flags & RG_CLAMP_ACC ? YEL " ACC" RST : "",
         o->clamp_flags & RG_CLAMP_PROX ? YEL " PROX" RST : "", o->clamp_flags & RG_CLAMP_JLIM ? YEL " JLIM" RST : "",
         o->clamp_flags & RG_CLAMP_GRIP ? YEL " GRIP" RST : "", o->clamp_flags & RG_CLAMP_STOP ? RED " STOP" RST : "",
         o->clamp_flags ? "" : GRN " none" RST);
    LINE(" ");
    LINE(" FAULTS AI: %s%-8s" RST "  PD: %s%-8s" RST "  E-STOP: %s" RST "  hand: %s",
         g_ai_mode ? BOLD RED : GRN, rg_fault_name(g_ai_mode), g_pd_mode ? BOLD RED : GRN, rg_fault_name(g_pd_mode),
         p->estop ? BOLD "\033[37;41m OPEN " : GRN "closed", p->hand_in ? YEL "reaching in" RST : "out");
    LINE(" AUDIT  edge-triggered authority log (%llu events)" , (unsigned long long)audit.total);
    for (int i = 0; i < 6; i++) {
        if ((uint64_t)i >= audit.total || i >= RG_AUDIT_N) { LINE(" "); continue; }
        const rg_audit_entry_t *e = &audit.e[(audit.total - 1 - (uint64_t)i) % RG_AUDIT_N];
        double et = ((double)e->t_ns - (double)g_t_start) / 1e9;
        LINE(DIM "   %+8.3fs" RST "  seq %-7u %s%-10s" RST " %-14s %s%-15s" RST " %4u us",
             et, e->seq, tier_color(e->tier), rg_tier_name(e->tier), rg_failover_name(e->failover),
             e->safety_fault ? RED : DIM, rg_safety_name(e->safety_fault), e->latency_us);
    }
    LINE(" ");
    if (g_caption[0]) LINE("\033[1;30;46m %s " RST, g_caption);
    else LINE(" ");
    if (g_toast[0] && rg_now_ns() < g_toast_until) LINE(" " MAG "%s" RST, g_toast);
    else LINE(" ");
    LINE(DIM " AI: [a]jitter [h]hang [c]crash [n]NaN [d]diverge  PD: [p]hang [k]crash  "
         "SCENE: [o]hand [t]collision [e]E-stop  [r]ack [x]clear [z]zero [q]quit" RST);
#undef LINE

    if (g_nocanvas) return;
    canvas_t cv;
    draw_canvas(&cv, p, o->tier, st->obstacle_m);
    const int col0 = 100;
    sb_printf(s, "\033[3;%dH" DIM "+%.*s+" RST, col0 - 1, CW, "------------------------------------------------------------------");
    for (int y = 0; y < CH; y++) {
        sb_printf(s, "\033[%d;%dH" DIM "|" RST, 4 + y, col0 - 1);
        const char *cur = NULL;
        for (int x = 0; x < CW; x++) {
            if (cv.col[y][x] != cur) { sb_printf(s, RST "%s", cv.col[y][x]); cur = cv.col[y][x]; }
            sb_printf(s, "%c", cv.ch[y][x]);
        }
        sb_printf(s, RST DIM "|" RST);
    }
    sb_printf(s, "\033[%d;%dH" DIM "+%.*s+" RST, 4 + CH, col0 - 1, CW, "------------------------------------------------------------------");
    sb_printf(s, "\033[%d;%dH" DIM " X target  @ tool  H hand  : trail" RST, 5 + CH, col0 - 1);
}

/* ------------------------------------------------------------------ terminal */
static struct termios g_tio;
static int g_tio_ok;

static void term_restore(void)
{
    if (g_tio_ok) tcsetattr(STDIN_FILENO, TCSANOW, &g_tio);
    if (!g_headless) { fputs("\033[?25h\033[?1049l", stdout); fflush(stdout); }
}

static void term_raw(void)
{
    if (tcgetattr(STDIN_FILENO, &g_tio) == 0) {
        struct termios t = g_tio;
        t.c_lflag &= ~(tcflag_t)(ICANON | ECHO);
        t.c_cc[VMIN] = 0;
        t.c_cc[VTIME] = 0;
        g_tio_ok = (tcsetattr(STDIN_FILENO, TCSANOW, &t) == 0);
    }
    fputs("\033[?1049h\033[?25l\033[2J", stdout);
    fflush(stdout);
}

static void usage(const char *p)
{
    fprintf(stderr, "usage: %s [-s] [-H] [-T seconds] [-p period_us] [-d deadline_us] [-P prio] [-f fps] [-A] [-C]\n"
                    "  -s scripted 9-scene walkthrough   -H headless (no dashboard; verdict + exit code)\n"
                    "  -A ASCII-only glyphs   -C compact: no arm canvas (terminals < 160 columns)\n", p);
}

int main(int argc, char **argv)
{
    int opt, script = 0, prio = 40, fps = 15;
    double seconds = 0.0;
    while ((opt = getopt(argc, argv, "sHT:p:d:P:f:ACh")) != -1) {
        switch (opt) {
        case 's': script = 1; break;
        case 'H': g_headless = 1; break;
        case 'T': seconds = atof(optarg); break;
        case 'p': g_period_us = (uint32_t)strtoul(optarg, NULL, 0); break;
        case 'd': g_deadline_us = (uint32_t)strtoul(optarg, NULL, 0); break;
        case 'P': prio = atoi(optarg); break;
        case 'f': fps = atoi(optarg); break;
        case 'A': g_ascii = 1; break;
        case 'C': g_nocanvas = 1; break;
        default: usage(argv[0]); return 2;
        }
    }
    if (g_period_us < 500) g_period_us = 500;
    if (fps < 1 || fps > 60) fps = 15;
    if (g_headless && seconds <= 0.0) seconds = script ? (double)SCRIPT_END : 10.0;

    char err[160];
    g_cli = rg_client_open(err, sizeof err);
    if (!g_cli) { fprintf(stderr, "rg_sim_demo: %s\n", err); return 1; }

    rg_pi_mutex_init(&g.lock);
    rg_plant_init(&g.plant);
    rg_client_fault(g_cli, RG_TARGET_AI, RG_FAULT_NONE, 0, 0);
    rg_client_fault(g_cli, RG_TARGET_PD, RG_FAULT_NONE, 0, 0);
    rg_client_ack(g_cli);
    rg_client_reset_stats(g_cli);
    rg_rt_lock();

    struct sigaction sa;
    memset(&sa, 0, sizeof sa);
    sa.sa_handler = on_sig;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);

    if (!g_headless) { term_raw(); atexit(term_restore); }
    else printf("rg_sim_demo headless: backend %s, %u Hz, deadline %u us, %.0f s%s\n",
                rg_client_backend(), 1000000u / g_period_us, g_deadline_us, seconds, script ? ", scripted" : "");

    g_t_start = rg_now_ns();
    pthread_t ctl;
    if (rg_thread_create(&ctl, control_thread, NULL, SCHED_FIFO, prio) != 0) {
        fprintf(stderr, "rg_sim_demo: cannot start control thread\n");
        return 1;
    }

    sb_t sb = { NULL, 0, 0 };
    sb.cap = 1 << 16; sb.b = malloc(sb.cap);
    size_t sidx = 0;
    const int frame_ms = 1000 / fps;
    while (g_run) {
        double t = (double)(rg_now_ns() - g_t_start) / 1e9;
        if (script) run_script((float)t, &sidx);
        if (seconds > 0.0 && t >= seconds) break;
        if (g_headless) { rg_sleep_us(20000); continue; }

        struct pollfd pfd = { .fd = STDIN_FILENO, .events = POLLIN, .revents = 0 };
        if (poll(&pfd, 1, frame_ms) > 0 && (pfd.revents & POLLIN)) {
            char kb[16];
            ssize_t k = read(STDIN_FILENO, kb, sizeof kb);
            for (ssize_t i = 0; i < k; i++) handle_key(kb[i]);
        }
        render(&sb);
        fwrite(sb.b, 1, sb.n, stdout);
        fflush(stdout);
    }
    g_run = 0;
    pthread_join(ctl, NULL);
    free(sb.b);
    if (!g_headless) term_restore();

    rg_stats_t rs;
    memset(&rs, 0, sizeof rs);
    rg_client_stats(g_cli, &rs);
    uint64_t tot = g.tiers[1] + g.tiers[2] + g.tiers[3];
    printf("\nReflexGate demo summary (%s)\n", rg_client_backend());
    printf("  cycles %llu @ %u Hz, deadline %u us\n", (unsigned long long)g.n, 1000000u / g_period_us, g_deadline_us);
    printf("  authority  AI %.1f%%  PD %.1f%%  SAFE_STOP %.1f%%\n",
           tot ? 100.0 * (double)g.tiers[1] / (double)tot : 0.0, tot ? 100.0 * (double)g.tiers[2] / (double)tot : 0.0,
           tot ? 100.0 * (double)g.tiers[3] / (double)tot : 0.0);
    printf("  router: ai_timeouts %llu ai_deaths %llu ai_envelope %llu pd_timeouts %llu pd_deaths %llu "
           "readmissions %llu safety_stops %llu\n",
           (unsigned long long)rs.ai_timeouts, (unsigned long long)rs.ai_deaths, (unsigned long long)rs.ai_envelope,
           (unsigned long long)rs.pd_timeouts, (unsigned long long)rs.pd_deaths, (unsigned long long)rs.readmissions,
           (unsigned long long)rs.safety_stops);
    printf("  max router latency %u us, max RTT %u us, overruns %llu\n",
           g.max_router, g.max_rtt, (unsigned long long)g.overruns);
    printf("  DEADLINE MISSES %llu   UNSAFE COMMANDS APPLIED %llu   IPC ERRORS %llu\n",
           (unsigned long long)g.misses, (unsigned long long)g.violations, (unsigned long long)g.ipc_errors);
    int ok = (g.violations == 0 && g.ipc_errors == 0);
    printf("  VERDICT: %s\n", ok ? (g.misses ? "SAFE (deadline misses present - non-RT host?)" : "PASS") : "FAIL");
    rg_client_close(g_cli);
    return ok ? 0 : 1;
}
