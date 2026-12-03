/*
 * rg_client_host.c - host (Linux/POSIX) backend: runs the real router core
 * and the real policies in-process, with an emulated worker transport that
 * reproduces the QNX failure semantics:
 *   - jitter / hang longer than the budget  -> RG_TX_TIMEOUT after exactly the
 *     budget (what TimerTimeout + MsgSend gives on QNX)
 *   - crash -> RG_TX_DEAD (ESRCH) and the worker stays dead for 600 ms, then
 *     "restarts" (what QPLMS repair="RESTART" gives on QNX)
 * A PTHREAD_PRIO_INHERIT mutex serializes callers, like the single-threaded
 * resource manager does on target.
 */
#ifdef __QNX__
#error "rg_client_host.c is the host backend; QNX uses rg_client_qnx.c"
#endif
#include <errno.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "rg_client.h"
#include "rg_router.h"
#include "rg_policy.h"
#include "rg_time.h"
#include "rg_rt.h"

#define HOST_RESTART_NS 600000000ull

typedef struct {
    int      dead;
    uint64_t restart_at;
    uint32_t rng;
} host_worker_t;

struct rg_client {
    pthread_mutex_t lock;
    rg_router_t     router;
    host_worker_t   w[2];
};

const char *rg_client_backend(void) { return "host:in-process (emulated QNX workers)"; }

static void spin_until(uint64_t t)
{
    /* sleep most of it, spin the tail for us-level accuracy */
    uint64_t now = rg_now_ns();
    if (t > now + 120000ull) rg_sleep_until(t - 100000ull);
    while (rg_now_ns() < t) { }
}

static rg_tx_t host_send(void *ctx, int target, const rg_worker_msg_t *m,
                         rg_worker_reply_t *rep, uint64_t budget_ns)
{
    struct rg_client *c = ctx;
    host_worker_t *w = &c->w[target];
    const uint64_t t0 = rg_now_ns();
    const uint64_t t_deadline = t0 + budget_ns;

    if (w->dead) {
        if (t0 < w->restart_at) return RG_TX_DEAD;   /* name_open -> ENOENT */
        w->dead = 0;                                  /* supervisor restarted it */
    }

    uint64_t delay_ns = 0;
    switch (m->fault.mode) {
    case RG_FAULT_CRASH:
        w->dead = 1;
        w->restart_at = t0 + HOST_RESTART_NS;
        return RG_TX_DEAD;                            /* MsgSend -> ESRCH */
    case RG_FAULT_HANG:
        delay_ns = (uint64_t)(m->fault.param_us ? m->fault.param_us : 500000u) * 1000ull;
        break;
    case RG_FAULT_JITTER:
        if (rg_xorshift32(&w->rng) % 100u < m->fault.pct)
            delay_ns = (uint64_t)(m->fault.param_us ? m->fault.param_us : 3000u) * 1000ull;
        break;
    default:
        break;
    }

    memset(rep, 0, sizeof *rep);
    if (target == RG_TARGET_AI) rg_ai_policy(&m->state, &rep->cmd);
    else                        rg_pd_policy(&m->state, &rep->cmd);
    rg_fault_apply_output(&m->fault, &rep->cmd);
    uint64_t t_done = rg_now_ns() + delay_ns;
    rep->worker_us = (uint32_t)((t_done - t0) / 1000u);

    if (t_done > t_deadline) {           /* kernel timeout fires at the budget */
        spin_until(t_deadline);
        return RG_TX_TIMEOUT;
    }
    if (delay_ns) spin_until(t_done);
    rep->status = 0;
    return RG_TX_OK;
}

static uint64_t host_clock(void) { return rg_now_ns(); }

rg_client_t *rg_client_open(char *err, size_t errlen)
{
    struct rg_client *c = calloc(1, sizeof *c);
    if (c == NULL) { if (err) snprintf(err, errlen, "out of memory"); return NULL; }
    rg_pi_mutex_init(&c->lock);
    rg_router_init(&c->router, host_send, c, host_clock);
    c->w[0].rng = 0x1234567u;
    c->w[1].rng = 0x89abcdefu;
    return c;
}

void rg_client_close(rg_client_t *c)
{
    if (c) { pthread_mutex_destroy(&c->lock); free(c); }
}

int rg_client_submit(rg_client_t *c, const rg_request_t *req, rg_response_t *resp)
{
    if (req->version != RG_PROTOCOL_VERSION) return EPROTO;
    pthread_mutex_lock(&c->lock);
    rg_route(&c->router, req, resp);
    pthread_mutex_unlock(&c->lock);
    return 0;
}

int rg_client_stats(rg_client_t *c, rg_stats_t *s)
{
    pthread_mutex_lock(&c->lock);
    *s = c->router.stats;
    pthread_mutex_unlock(&c->lock);
    return 0;
}

int rg_client_audit(rg_client_t *c, rg_audit_t *a)
{
    pthread_mutex_lock(&c->lock);
    *a = c->router.audit;
    pthread_mutex_unlock(&c->lock);
    return 0;
}

int rg_client_fault(rg_client_t *c, uint32_t target, uint32_t mode, uint32_t param_us, uint32_t pct)
{
    rg_fault_req_t f;
    memset(&f, 0, sizeof f);
    f.target = target; f.fault.mode = mode; f.fault.param_us = param_us; f.fault.pct = pct;
    pthread_mutex_lock(&c->lock);
    int rc = rg_router_set_fault(&c->router, &f);
    pthread_mutex_unlock(&c->lock);
    return rc == 0 ? 0 : EINVAL;
}

int rg_client_ack(rg_client_t *c)
{
    pthread_mutex_lock(&c->lock);
    rg_router_ack(&c->router);
    pthread_mutex_unlock(&c->lock);
    return 0;
}

int rg_client_reset_stats(rg_client_t *c)
{
    pthread_mutex_lock(&c->lock);
    rg_router_reset_stats(&c->router);
    pthread_mutex_unlock(&c->lock);
    return 0;
}
