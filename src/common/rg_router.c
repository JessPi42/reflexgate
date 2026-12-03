/* rg_router.c - see rg_router.h. Portable C11; no allocation, no locks,
 * no unbounded loops: worst case = 2 MsgSends + constant work. */
#include <string.h>
#include "rg_router.h"
#include "rg_envelope.h"

#define RG_DEFAULT_RESERVE_NS    150000ull   /* 150 us */
#define RG_DEFAULT_MIN_TRY_NS     30000ull   /*  30 us */
#define RG_DEFAULT_AI_PCT            60u
#define RG_DEFAULT_QUARANTINE_NS 250000000ull /* 250 ms */
#define RG_DEFAULT_PROBE_NS         250000ull   /* 250 us: AI timeout while on probation */
#define RG_DEFAULT_PROBATION_N       50u     /* 100 ms of clean output @500 Hz */

void rg_router_init(rg_router_t *r, rg_send_fn send, void *send_ctx, rg_clock_fn now)
{
    memset(r, 0, sizeof *r);
    r->send          = send;
    r->send_ctx      = send_ctx;
    r->now           = now;
    r->reserve_ns    = RG_DEFAULT_RESERVE_NS;
    r->min_try_ns    = RG_DEFAULT_MIN_TRY_NS;
    r->ai_pct        = RG_DEFAULT_AI_PCT;
    r->quarantine_ns = RG_DEFAULT_QUARANTINE_NS;
    r->probe_ns      = RG_DEFAULT_PROBE_NS;
    r->probation_n   = RG_DEFAULT_PROBATION_N;
    r->ai_state      = RG_AI_ACTIVE;
    r->last_tier     = RG_TIER_NONE;
}

int rg_router_set_fault(rg_router_t *r, const rg_fault_req_t *f)
{
    if (f->target > RG_TARGET_PD || f->fault.mode > RG_FAULT_DIVERGE) return -1;
#ifdef RG_NO_FAULT_INJECTION
    (void)r;
    return f->fault.mode == RG_FAULT_NONE ? 0 : -1;   /* production: only "clear" */
#else
    r->fault[f->target] = f->fault;
    if (r->fault[f->target].mode == RG_FAULT_JITTER && r->fault[f->target].pct == 0)
        r->fault[f->target].pct = 25;
    return 0;
#endif
}

void rg_router_ack(rg_router_t *r) { r->latched_sf = RG_SF_NONE; }

void rg_router_reset_stats(rg_router_t *r)
{
    memset(&r->stats, 0, sizeof r->stats);
    memset(&r->audit, 0, sizeof r->audit);
}

/* One worker hop. Returns 1 (and fills cmd, wus) if the proposal is usable. */
static int consult(rg_router_t *r, int target, const rg_request_t *req,
                   uint64_t budget_ns, rg_cmd_t *cmd, uint32_t *wus, uint32_t *why)
{
    const int ai = (target == RG_TARGET_AI);
    rg_tx_t tx = RG_TX_TIMEOUT;
    rg_worker_reply_t rep;
    memset(&rep, 0, sizeof rep);

    if (budget_ns >= r->min_try_ns) {
        rg_worker_msg_t m;
        memset(&m, 0, sizeof m);
        m.type      = RG_MSG_WORK;
        m.budget_us = (uint32_t)(budget_ns / 1000u);
        m.seq       = req->seq;
        m.fault     = r->fault[target];
        m.state     = req->state;
        tx = r->send(r->send_ctx, target, &m, &rep, budget_ns);
        if (r->fault[target].mode == RG_FAULT_CRASH)      /* crash is one-shot */
            r->fault[target].mode = RG_FAULT_NONE;
    }

    switch (tx) {
    case RG_TX_OK:
        if (rep.status != 0) {
            *why = ai ? RG_FO_AI_ERROR : RG_FO_PD_ERROR;
            if (ai) r->stats.ai_errors++; else r->stats.pd_errors++;
            return 0;
        }
        if (rg_env_reject(&rep.cmd)) {
            *why = ai ? RG_FO_AI_ENVELOPE : RG_FO_PD_ENVELOPE;
            if (ai) r->stats.ai_envelope++; else r->stats.pd_envelope++;
            return 0;
        }
        *cmd = rep.cmd;
        *wus = rep.worker_us;
        return 1;
    case RG_TX_TIMEOUT:
        *why = ai ? RG_FO_AI_TIMEOUT : RG_FO_PD_TIMEOUT;
        if (ai) r->stats.ai_timeouts++; else r->stats.pd_timeouts++;
        return 0;
    case RG_TX_DEAD:
        *why = ai ? RG_FO_AI_DEAD : RG_FO_PD_DEAD;
        if (ai) r->stats.ai_deaths++; else r->stats.pd_deaths++;
        return 0;
    default:
        *why = ai ? RG_FO_AI_ERROR : RG_FO_PD_ERROR;
        if (ai) r->stats.ai_errors++; else r->stats.pd_errors++;
        return 0;
    }
}

static void audit_push(rg_router_t *r, const rg_response_t *o, uint64_t t)
{
    rg_audit_entry_t *e = &r->audit.e[r->audit.total % RG_AUDIT_N];
    e->t_ns         = t;
    e->seq          = o->seq;
    e->tier         = (uint16_t)o->tier;
    e->failover     = (uint16_t)o->failover;
    e->safety_fault = (uint16_t)o->safety_fault;
    e->clamp_flags  = (uint16_t)o->clamp_flags;
    e->latency_us   = o->latency_us;
    r->audit.total++;
}

void rg_route(rg_router_t *r, const rg_request_t *req, rg_response_t *o)
{
    const uint64_t t0     = r->now();
    const uint64_t budget = (uint64_t)req->deadline_us * 1000ull;
    const uint64_t t_end  = t0 + budget;
    const rg_arm_state_t *s = &req->state;
    rg_cmd_t cmd;
    uint64_t usable;
    uint32_t wus = 0, why = RG_FO_NONE, sf = RG_SF_NONE;

    memset(&cmd, 0, sizeof cmd);

    memset(o, 0, sizeof *o);
    o->version = RG_PROTOCOL_VERSION;
    o->seq     = req->seq;
    r->stats.requests++;

    /* ---- 0. request + sensor sanity, hardware interlocks --------------- */
    if (budget == 0) { sf = RG_SF_BAD_REQUEST; why = RG_FO_INTERLOCK; goto safe_stop; }
    if (!rg_env_state_valid(s)) { sf = RG_SF_SENSOR_INVALID; why = RG_FO_INTERLOCK; goto safe_stop; }
    sf = rg_env_interlock(s);
    if (sf != RG_SF_NONE) {
        if (sf == RG_SF_ESTOP || sf == RG_SF_TORQUE_LIMIT) r->latched_sf = sf;
        why = RG_FO_INTERLOCK;
        goto safe_stop;
    }
    if (r->latched_sf != RG_SF_NONE) { sf = RG_SF_LATCHED; why = RG_FO_INTERLOCK; goto safe_stop; }

    usable = budget > r->reserve_ns ? budget - r->reserve_ns : 0;
    if (usable < r->min_try_ns) { sf = RG_SF_NO_BUDGET; why = RG_FO_NO_BUDGET; goto safe_stop; }

    /* ---- 1. Tier 1: AI policy ------------------------------------------ */
    if (r->ai_state == RG_AI_QUARANTINE && t0 >= r->quarantine_until) {
        r->ai_state = RG_AI_PROBATION;
        r->probation_cnt = 0;
    }
    if (r->ai_state == RG_AI_QUARANTINE) {
        why = RG_FO_AI_QUARANTINE;
        r->stats.ai_quarantined++;
    } else {
        uint64_t b1 = usable * r->ai_pct / 100u;
        /* Re-probe of a quarantined AI (PROBATION): the PD already holds
         * authority, so the AI only needs a short, tight window. Capping it
         * means a still-hung AI can never burn the PD's share of the cycle,
         * even when the kernel timeout is quantised to the clock tick. */
        if (r->ai_state == RG_AI_PROBATION && r->probe_ns && b1 > r->probe_ns)
            b1 = r->probe_ns;
        uint32_t ai_why = RG_FO_NONE;
        if (consult(r, RG_TARGET_AI, req, b1, &cmd, &wus, &ai_why)) {
            if (r->ai_state == RG_AI_PROBATION && ++r->probation_cnt >= r->probation_n) {
                r->ai_state = RG_AI_ACTIVE;            /* trust re-earned */
                r->stats.readmissions++;
            }
            if (r->ai_state == RG_AI_ACTIVE) { o->tier = RG_TIER_AI; goto shield; }
            why = RG_FO_AI_PROBATION;                  /* shadow only */
        } else {
            why = ai_why;
            r->ai_state = RG_AI_QUARANTINE;
            r->quarantine_until = r->now() + r->quarantine_ns;
            r->probation_cnt = 0;
        }
    }

    /* ---- 2. Tier 2: PD backup with whatever budget is left -------------- */
    {
        uint64_t now = r->now();
        uint64_t left = (t_end > now + r->reserve_ns) ? t_end - now - r->reserve_ns : 0;
        uint32_t pd_why = RG_FO_NONE;
        if (consult(r, RG_TARGET_PD, req, left, &cmd, &wus, &pd_why)) {
            o->tier = RG_TIER_PD;
            goto shield;
        }
        if (why == RG_FO_NONE) why = pd_why;
    }
    sf = RG_SF_BOTH_TIERS_FAIL;
    /* fall through */

safe_stop:
    /* ---- 3. Tier 3: hardware-envelope safe-stop, local and bounded ------ */
    o->tier = RG_TIER_SAFE_STOP;
    rg_env_safe_stop(s, &o->cmd);
    o->proposed    = o->cmd;
    o->clamp_flags = RG_CLAMP_STOP;
    r->stats.safety_stops++;
    goto done;

shield:
    o->proposed    = cmd;
    o->clamp_flags = rg_env_shield(s, &cmd);
    o->cmd         = cmd;
    o->worker_us   = wus;
    if (o->clamp_flags) r->stats.clamped++;

done: {
        const uint64_t t1 = r->now();
        const uint64_t dt = t1 - t0;
        o->failover     = why;
        o->safety_fault = sf;
        o->latency_us   = (uint32_t)(dt / 1000u);
        o->deadline_met = (budget != 0 && dt <= budget);
        o->ai_state     = r->ai_state;
        o->ai_probation = r->probation_cnt;
        o->latched      = (r->latched_sf != RG_SF_NONE);
        r->stats.served[o->tier]++;
        if (!o->deadline_met) r->stats.deadline_misses++;
        if (o->latency_us > r->stats.max_latency_us) r->stats.max_latency_us = o->latency_us;
        r->stats.last_latency_us = o->latency_us;

        /* edge-triggered audit: every change of authority / reason / fault */
        if (o->tier != r->last_tier || why != r->last_failover || sf != r->last_sf) {
            audit_push(r, o, t1);
            if (r->on_event) r->on_event(r->event_ctx, o);
            r->last_tier = o->tier; r->last_failover = why; r->last_sf = sf;
        }
    }
}
