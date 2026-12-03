/*
 * reflexgate_d.c - ReflexGate safety router: QNX 8.0 resource manager at
 * /dev/reflexgate (mode 0666: any local client, no sudo; secpol narrows it).
 *
 * For every control-loop request (hard deadline, typically 1 ms @ 500 Hz):
 *   0. validate the sensor frame, evaluate hardware interlocks
 *      (E-stop, collision torque, human separation)          -> Tier 3 if tripped
 *   1. MsgSend to rg_policy_ai under TimerTimeout(CLOCK_MONOTONIC,
 *      _NTO_TIMEOUT_SEND | _NTO_TIMEOUT_REPLY) = ai_pct% of usable budget
 *   2. on ETIMEDOUT / ESRCH / EBADF / bad output: MsgSend to rg_policy_pd with
 *      what is left of the budget minus the Tier-3 reserve
 *   3. if both fail: deterministic safe-stop computed locally (no IPC)
 *   4. whatever was accepted goes through the envelope shield
 *   5. every authority change is audited (ring via devctl + slog2)
 * The routing logic itself is src/common/rg_router.c (host-tested).
 *
 * QNX 8.0 APIs (same calls/signatures as qnx-skeleton/src/resmgr/gatekeeper.c,
 * which compiled warning-free and ran on a QNX 8.0 QEMU target):
 *   dispatch_create, resmgr_attach, iofunc_func_init, iofunc_attr_init,
 *   iofunc_devctl_default, _IO_INPUT_PAYLOAD, _IO_OUTPUT_PAYLOAD, _RESMGR_PTR,
 *   dispatch_context_alloc, dispatch_block, dispatch_handler, name_open,
 *   name_close, MsgSend, TimerTimeout, SIGEV_UNBLOCK_INIT,
 *   pthread_setschedparam(SCHED_FIFO), mlockall, slog2.
 *
 * Timeout precision (QNX 8.0): the kernel is tickless but ordinary timeouts are
 * tick-aligned, so TimerTimeout(510 us) really fires at ~1 ms and a hung AI would
 * consume the whole 1 ms cycle, starving the PD backup. ClockPeriod() can no
 * longer change that at runtime (ENOTSUP on 8.0), so before every worker
 * MsgSend the router arms TIMER_TOLERANCE=1 ns (rg_rt_hrt_arm), which makes the
 * kernel use a high-resolution timer (PROCMGR_AID_HIGH_RESOLUTION_TIMER;
 * root has it, secpol type needs "high_resolution_timer"). If the ability is
 * missing it logs a warning and falls back to tick-aligned timeouts (still safe:
 * tier 3 catches the miss).
 *
 * Usage: reflexgate_d [-v] [-P prio] [-r reserve_us] [-s ai_pct] [-q quarantine_ms]
 *                     [-n probation_n] [-p probe_us] [-H 0|1] [-a ai_name]
 *                     [-b pd_name] [-F]
 *   -p  cap (us) on the AI timeout while re-probing a quarantined AI (default 250; 0 = no cap)
 *   -H  high-resolution worker timeouts (default 1; 0 = tick-aligned, for A/B tests)
 *   -F  production lock: refuse RG_DEVCTL_FAULT (fault injection) requests
 */
#ifndef __QNX__
#error "reflexgate_d is QNX-only (resource manager). On the host use 'make host test'."
#endif
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <pthread.h>
#include <sched.h>
#include <sys/iofunc.h>
#include <sys/resmgr.h>
#include <sys/dispatch.h>
#include <sys/neutrino.h>
#include <sys/siginfo.h>
#include <devctl.h>

#include "rg_protocol.h"
#include "rg_router.h"
#include "rg_time.h"
#include "rg_rt.h"
#include "rg_log.h"

/* ---- worker transport --------------------------------------------------- */
typedef struct {
    const char *name;
    int         coid;           /* -1 = not connected (lazy (re)connect) */
} worker_conn_t;

static worker_conn_t g_workers[2] = { { RG_WORKER_AI, -1 }, { RG_WORKER_PD, -1 } };
static rg_router_t   g_router;
static int           g_fault_lock;
static int           g_hrt;         /* high-resolution worker timeouts active */

static void conn_drop(worker_conn_t *w)
{
    if (w->coid != -1) { name_close(w->coid); w->coid = -1; }
}

static int conn_get(worker_conn_t *w)
{
    if (w->coid == -1)
        w->coid = name_open(w->name, 0);   /* ENOENT while QPLMS restarts it */
    return w->coid;
}

/*
 * One MsgSend with a hard, kernel-enforced timeout. Works against a hung
 * worker because worker channels have no _NTO_CHF_UNBLOCK (rg_worker_chan.h).
 */
static rg_tx_t qnx_send(void *ctx, int target, const rg_worker_msg_t *msg,
                        rg_worker_reply_t *rep, uint64_t budget_ns)
{
    worker_conn_t *w = &((worker_conn_t *)ctx)[target];
    int coid = conn_get(w);
    if (coid == -1)
        return RG_TX_DEAD;

    struct sigevent ev;
    SIGEV_UNBLOCK_INIT(&ev);
    uint64_t timeout = budget_ns;

    /* TimerTimeout is one-shot and applies to the NEXT kernel call: it must
     * immediately precede MsgSend. */
    if (g_hrt) rg_rt_hrt_arm();     /* 1 ns tolerance => exact (not tick-aligned) expiry */
    TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_SEND | _NTO_TIMEOUT_REPLY,
                 &ev, &timeout, NULL);
    long rc = MsgSend(coid, msg, sizeof *msg, rep, sizeof *rep);
    if (rc != -1)
        return RG_TX_OK;

    switch (errno) {
    case ETIMEDOUT:
        /* the worker may still hold the old message: drop the connection so
         * a late reply can never be confused with a new request */
        conn_drop(w);
        return RG_TX_TIMEOUT;
    case ESRCH:     /* worker died while we were SEND/REPLY blocked */
    case EBADF:     /* connection gone (worker restarted)          */
    case ENOENT:
    case EPIPE:
        conn_drop(w);
        return RG_TX_DEAD;
    default:
        return RG_TX_ERROR;
    }
}

static uint64_t qnx_clock(void) { return rg_now_ns(); }

static void on_event(void *ctx, const rg_response_t *o)
{
    (void)ctx;
    if (o->safety_fault != RG_SF_NONE)
        RG_LOGF(RG_LOG_ERR, "seq=%u SAFE_STOP fault=%s(0x%02x) reason=%s lat=%uus",
                o->seq, rg_safety_name(o->safety_fault), o->safety_fault,
                rg_failover_name(o->failover), o->latency_us);
    else
        RG_LOGF(o->tier == RG_TIER_AI ? RG_LOG_INFO : RG_LOG_WARN,
                "seq=%u authority=%s reason=%s ai=%s lat=%uus",
                o->seq, rg_tier_name(o->tier), rg_failover_name(o->failover),
                rg_ai_state_name(o->ai_state), o->latency_us);
}

/* ---- resource manager --------------------------------------------------- */
static resmgr_connect_funcs_t g_connect_funcs;
static resmgr_io_funcs_t      g_io_funcs;
static iofunc_attr_t          g_attr;

#define RG_MAX2(a, b) ((a) > (b) ? (a) : (b))
#define RG_MAX_PAYLOAD RG_MAX2(RG_MAX2(sizeof(rg_devctl_t), sizeof(rg_stats_t)), \
                               RG_MAX2(sizeof(rg_audit_t), sizeof(rg_fault_req_t)))

static int io_devctl(resmgr_context_t *ctp, io_devctl_t *msg, RESMGR_OCB_T *ocb)
{
    int status;
    if ((status = iofunc_devctl_default(ctp, msg, ocb)) != _RESMGR_DEFAULT)
        return status;

    void  *in_data  = _IO_INPUT_PAYLOAD(msg);
    void  *out_data = _IO_OUTPUT_PAYLOAD(msg);
    size_t nbytes   = 0;

    switch (msg->i.dcmd) {
    case RG_DEVCTL_SUBMIT: {
        if (msg->i.nbytes < sizeof(rg_request_t))
            return EINVAL;
        rg_request_t  req;
        rg_response_t resp;
        memcpy(&req, in_data, sizeof req);      /* copy out before the reply overwrites */
        if (req.version != RG_PROTOCOL_VERSION)
            return EPROTO;
        rg_route(&g_router, &req, &resp);
        memcpy(out_data, &resp, sizeof resp);
        nbytes = sizeof resp;
        break;
    }
    case RG_DEVCTL_STATS:
        memcpy(out_data, &g_router.stats, sizeof g_router.stats);
        nbytes = sizeof g_router.stats;
        break;
    case RG_DEVCTL_AUDIT:
        memcpy(out_data, &g_router.audit, sizeof g_router.audit);
        nbytes = sizeof g_router.audit;
        break;
    case RG_DEVCTL_FAULT: {
        if (msg->i.nbytes < sizeof(rg_fault_req_t))
            return EINVAL;
        rg_fault_req_t f;
        memcpy(&f, in_data, sizeof f);
        if (g_fault_lock && f.fault.mode != RG_FAULT_NONE)
            return EPERM;                       /* -F: production lock */
        if (rg_router_set_fault(&g_router, &f) != 0)
            return EINVAL;
        RG_LOGF(RG_LOG_WARN, "fault injection: %s <- %s (param=%uus pct=%u)",
                f.target == RG_TARGET_AI ? "AI" : "PD", rg_fault_name(f.fault.mode),
                f.fault.param_us, f.fault.pct);
        break;
    }
    case RG_DEVCTL_ACK:
        RG_LOGF(RG_LOG_WARN, "operator acknowledged latched safety fault");
        rg_router_ack(&g_router);
        break;
    case RG_DEVCTL_RESET_STATS:
        rg_router_reset_stats(&g_router);
        break;
    default:
        return ENOSYS;
    }

    memset(&msg->o, 0, sizeof msg->o);
    msg->o.ret_val = EOK;
    return _RESMGR_PTR(ctp, &msg->o, sizeof msg->o + nbytes);
}

int main(int argc, char **argv)
{
    int opt, verbose = 0, prio = 50;
    unsigned long reserve_us = 150, quarantine_ms = 250, probation_n = 50, ai_pct = 60;
    unsigned long probe_us = 250, want_hrt = 1;

    while ((opt = getopt(argc, argv, "vP:r:s:q:n:p:H:a:b:Fh")) != -1) {
        switch (opt) {
        case 'v': verbose = 1; break;
        case 'P': prio = atoi(optarg); break;
        case 'r': reserve_us = strtoul(optarg, NULL, 0); break;
        case 's': ai_pct = strtoul(optarg, NULL, 0); break;
        case 'q': quarantine_ms = strtoul(optarg, NULL, 0); break;
        case 'n': probation_n = strtoul(optarg, NULL, 0); break;
        case 'p': probe_us = strtoul(optarg, NULL, 0); break;
        case 'H': want_hrt = strtoul(optarg, NULL, 0); break;
        case 'a': g_workers[RG_TARGET_AI].name = optarg; break;
        case 'b': g_workers[RG_TARGET_PD].name = optarg; break;
        case 'F': g_fault_lock = 1; break;
        default:
            fprintf(stderr, "usage: %s [-v] [-P prio] [-r reserve_us] [-s ai_pct] "
                            "[-q quarantine_ms] [-n probation_n] [-p probe_us] [-H 0|1] "
                            "[-a ai_name] [-b pd_name] [-F]\n",
                    argv[0]);
            return EXIT_FAILURE;
        }
    }
    if (ai_pct == 0 || ai_pct > 95) ai_pct = 60;

    rg_log_init("reflexgate_d", verbose);

    if (want_hrt) {
        int e = rg_rt_hrt_arm();        /* probe: does this process hold the ability? */
        if (e == 0) {
            g_hrt = 1;
            RG_LOGF(RG_LOG_INFO, "high-resolution worker timeouts enabled (TIMER_TOLERANCE)");
        } else {
            RG_LOGF(RG_LOG_WARN, "high-resolution timer refused (%s): worker timeouts are "
                    "tick-aligned (~1 ms); AI-hang re-probes may consume the whole cycle "
                    "(grant PROCMGR_AID_HIGH_RESOLUTION_TIMER / run as root)", strerror(e));
        }
    }

    int rc = rg_rt_fifo(prio);
    if (rc != EOK) RG_LOGF(RG_LOG_WARN, "SCHED_FIFO %d failed: %s", prio, strerror(rc));
    if (rg_rt_lock() != 0) RG_LOGF(RG_LOG_WARN, "mlockall failed (continuing)");

    rg_router_init(&g_router, qnx_send, g_workers, qnx_clock);
    g_router.reserve_ns    = (uint64_t)reserve_us * 1000ull;
    g_router.ai_pct        = (uint32_t)ai_pct;
    g_router.quarantine_ns = (uint64_t)quarantine_ms * 1000000ull;
    g_router.probation_n   = probation_n ? (uint32_t)probation_n : 1u;
    g_router.probe_ns      = (uint64_t)probe_us * 1000ull;
    g_router.on_event      = on_event;

    dispatch_t *dpp = dispatch_create();
    if (dpp == NULL) { perror("dispatch_create"); return EXIT_FAILURE; }

    resmgr_attr_t rattr;
    memset(&rattr, 0, sizeof rattr);
    rattr.nparts_max   = 1;
    rattr.msg_max_size = sizeof(io_devctl_t) + RG_MAX_PAYLOAD + 256;

    iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &g_connect_funcs,
                     _RESMGR_IO_NFUNCS, &g_io_funcs);
    g_io_funcs.devctl = io_devctl;

    /* 0666: any local process may open it, so the demo/bench/ctl run without
     * sudo. Who may actually connect is narrowed by secpol in production. */
    iofunc_attr_init(&g_attr, S_IFNAM | 0666, NULL, NULL);

    if (resmgr_attach(dpp, &rattr, RG_RESMGR_PATH, _FTYPE_ANY, 0,
                      &g_connect_funcs, &g_io_funcs, &g_attr) == -1) {
        perror("resmgr_attach " RG_RESMGR_PATH);
        return EXIT_FAILURE;
    }

    dispatch_context_t *ctp = dispatch_context_alloc(dpp);
    if (ctp == NULL) { perror("dispatch_context_alloc"); return EXIT_FAILURE; }

    RG_LOGF(RG_LOG_INFO, "up: %s prio=%d ai=%s pd=%s reserve=%luus ai_share=%lu%% "
            "quarantine=%lums probation=%lu probe=%luus hrt=%s faults=%s",
            RG_RESMGR_PATH, prio, g_workers[0].name, g_workers[1].name, reserve_us, ai_pct,
            quarantine_ms, probation_n, probe_us, g_hrt ? "on" : "off",
            g_fault_lock ? "LOCKED" : "enabled");
    if (!verbose)
        fprintf(stderr, "reflexgate_d: %s up (SCHED_FIFO %d, reserve %lu us, AI share %lu%%)\n",
                RG_RESMGR_PATH, prio, reserve_us, ai_pct);

    /* Single-threaded on purpose: requests are served in priority order
     * (message passing queues by priority and this thread inherits the
     * client's priority) and the router state needs no locks. */
    for (;;) {
        dispatch_context_t *c = dispatch_block(ctp);
        if (c == NULL) {
            if (errno == EINTR) continue;
            perror("dispatch_block");
            return EXIT_FAILURE;
        }
        ctp = c;
        dispatch_handler(ctp);
    }
}
