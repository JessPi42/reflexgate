/*
 * rg_router.h - the 3-tier deterministic safety pipeline, transport-agnostic.
 *
 * reflexgate_d plugs in a QNX transport (MsgSend + TimerTimeout to the
 * worker channels); the host build and unit tests plug in an in-process one.
 * The decision logic below is therefore exactly what runs on the target.
 *
 *   request --> sensor validity + interlocks (E-stop, torque, separation)
 *           --> Tier 1 AI   (MsgSend, kernel timeout = ai_pct% of usable budget)
 *           --> Tier 2 PD   (MsgSend, kernel timeout = what is left - reserve)
 *           --> Tier 3 SAFE-STOP (local, bounded, always available)
 *           --> envelope shield on whatever was accepted --> response
 *
 * AI authority is a circuit breaker with hysteresis:
 *   ACTIVE --fault--> QUARANTINE (cool-down, AI not consulted, zero cost)
 *          --cool-down over--> PROBATION (AI consulted in shadow, PD keeps
 *          authority) --N consecutive good proposals--> ACTIVE
 */
#ifndef RG_ROUTER_H
#define RG_ROUTER_H
#include <stdint.h>
#include "rg_protocol.h"

typedef enum { RG_TX_OK = 0, RG_TX_TIMEOUT, RG_TX_DEAD, RG_TX_ERROR } rg_tx_t;

typedef rg_tx_t (*rg_send_fn)(void *ctx, int target, const rg_worker_msg_t *msg,
                              rg_worker_reply_t *rep, uint64_t budget_ns);
typedef uint64_t (*rg_clock_fn)(void);
/* Called when (tier, failover, safety_fault) changes: slog2 / audit hook. */
typedef void (*rg_event_fn)(void *ctx, const rg_response_t *resp);

typedef struct {
    /* plumbing */
    rg_send_fn  send;
    void       *send_ctx;
    rg_clock_fn now;
    rg_event_fn on_event;
    void       *event_ctx;
    /* tuning */
    uint64_t    reserve_ns;      /* budget kept back for tier 3 + reply       */
    uint64_t    min_try_ns;      /* don't MsgSend with less than this         */
    uint32_t    ai_pct;          /* AI share of the usable budget             */
    uint64_t    quarantine_ns;   /* AI cool-down after a fault                */
    uint64_t    probe_ns;        /* cap on the AI timeout while it is on probation:
                                    a re-probe of a still-hung AI must leave the
                                    PD backup a bounded budget (0 = no cap)     */
    uint32_t    probation_n;     /* good shadow proposals to regain authority */
    /* state */
    uint32_t    ai_state;
    uint64_t    quarantine_until;
    uint32_t    probation_cnt;
    uint32_t    latched_sf;      /* ESTOP / TORQUE latch until acknowledged   */
    uint32_t    last_tier, last_failover, last_sf;
    rg_fault_t  fault[2];        /* demo fault injection per worker           */
    rg_stats_t  stats;
    rg_audit_t  audit;
} rg_router_t;

void rg_router_init(rg_router_t *r, rg_send_fn send, void *send_ctx, rg_clock_fn now);
void rg_route(rg_router_t *r, const rg_request_t *req, rg_response_t *resp);
int  rg_router_set_fault(rg_router_t *r, const rg_fault_req_t *f);
void rg_router_ack(rg_router_t *r);          /* operator acknowledges latch   */
void rg_router_reset_stats(rg_router_t *r);

#endif
