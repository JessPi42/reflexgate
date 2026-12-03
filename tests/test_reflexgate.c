/*
 * test_reflexgate.c - host unit + integration tests (make test).
 * Exercises the exact router / envelope / policy code that runs inside
 * reflexgate_d and the workers on QNX, through a scriptable mock transport
 * and a fake clock, plus closed-loop runs on the simulated arm.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "rg_protocol.h"
#include "rg_model.h"
#include "rg_policy.h"
#include "rg_envelope.h"
#include "rg_router.h"
#include "rg_plant.h"
#include "rg_client.h"
#include "rg_time.h"
#include "rg_mlp_weights.h"

static int g_pass, g_fail;
#define CHECK(cond, ...) do {                                              \
        if (cond) g_pass++;                                                \
        else { g_fail++; printf("  FAIL %s:%d: ", __FILE__, __LINE__);     \
               printf(__VA_ARGS__); printf("\n"); }                        \
    } while (0)
#define SECTION(name) printf("[test] %s\n", name)

/* ---- fake clock + mock transport ---------------------------------------- */
static uint64_t g_clock;
static uint64_t fake_now(void) { return g_clock; }

typedef struct {
    rg_tx_t  result[2];      /* what each worker "does"                  */
    uint64_t cost_ns[2];     /* simulated time consumed by a call        */
    int      calls[2];
    uint64_t budget[2];      /* last budget offered                      */
    rg_cmd_t out[2];
    uint32_t last_fault[2];
} mock_t;

static rg_tx_t mock_send(void *ctx, int target, const rg_worker_msg_t *m,
                         rg_worker_reply_t *rep, uint64_t budget_ns)
{
    mock_t *mk = ctx;
    mk->calls[target]++;
    mk->budget[target] = budget_ns;
    mk->last_fault[target] = m->fault.mode;
    if (mk->result[target] == RG_TX_TIMEOUT) { g_clock += budget_ns; return RG_TX_TIMEOUT; }
    g_clock += mk->cost_ns[target];
    if (mk->result[target] != RG_TX_OK) return mk->result[target];
    memset(rep, 0, sizeof *rep);
    rep->cmd = mk->out[target];
    rep->worker_us = (uint32_t)(mk->cost_ns[target] / 1000);
    return RG_TX_OK;
}

static void nominal_state(rg_arm_state_t *s)
{
    memset(s, 0, sizeof *s);
    s->q[0] = 0.3f; s->q[1] = 1.2f;
    s->target[0] = 0.45f; s->target[1] = 0.15f;
    s->obstacle_m = 1.0f; s->grip_req_n = 20.0f; s->grip_meas_n = 18.0f;
    s->dt_s = 0.002f;
}

static void mk_req(rg_request_t *r, uint32_t deadline_us)
{
    memset(r, 0, sizeof *r);
    r->version = RG_PROTOCOL_VERSION;
    r->deadline_us = deadline_us;
    nominal_state(&r->state);
}

static void setup(rg_router_t *rt, mock_t *mk)
{
    memset(mk, 0, sizeof *mk);
    mk->result[0] = mk->result[1] = RG_TX_OK;
    mk->cost_ns[0] = 20000; mk->cost_ns[1] = 5000;
    mk->out[0].v[0] = 0.04f; mk->out[0].v[1] = -0.03f; mk->out[0].grip_n = 20.0f;
    mk->out[1].v[0] = 0.02f; mk->out[1].v[1] = -0.01f; mk->out[1].grip_n = 20.0f;
    g_clock = 1000000000ull;
    rg_router_init(rt, mock_send, mk, fake_now);
}

/* ---- tests -------------------------------------------------------------- */
static void test_kinematics(void)
{
    SECTION("kinematics: FK/IK round trip, Jacobian vs finite difference");
    float worst = 0.0f;
    for (int i = 0; i < 200; i++) {
        float q[2] = { -1.5f + 3.0f * (float)i / 200.0f, 0.3f + 2.0f * (float)((i * 37) % 200) / 200.0f };
        float x, y, qi[2], x2, y2;
        rg_fk(q, &x, &y);
        rg_ik(x, y, qi);
        rg_fk(qi, &x2, &y2);
        float e = hypotf(x - x2, y - y2);
        if (e > worst) worst = e;
    }
    CHECK(worst < 1e-4f, "IK round-trip error %.2e m", (double)worst);
    float q[2] = { 0.4f, 1.1f }, J[2][2], x0, y0, x1, y1, h = 1e-3f;
    rg_jacobian(q, J);
    rg_fk(q, &x0, &y0);
    float qh[2] = { q[0] + h, q[1] };
    rg_fk(qh, &x1, &y1);
    CHECK(fabsf((x1 - x0) / h - J[0][0]) < 1e-2f && fabsf((y1 - y0) / h - J[1][0]) < 1e-2f, "Jacobian col 0");
    float far[2];
    CHECK(rg_ik(5.0f, 0.0f, far) == 0, "unreachable target is projected");
    CHECK(fabsf(rg_seg_dist(0.0f, 1.0f, -1.0f, 0.0f, 1.0f, 0.0f) - 1.0f) < 1e-6f, "segment distance");
}

static void test_mlp(void)
{
    SECTION("AI policy: int8 MLP forward pass matches the Python reference");
    float worst = 0.0f;
    for (int g = 0; g < RG_MLP_N_GOLDEN; g++) {
        float out[3];
        rg_mlp_forward(&rg_mlp_golden_in[g * 8], out);
        for (int k = 0; k < 3; k++) {
            float e = fabsf(out[k] - rg_mlp_golden_out[g * 3 + k]);
            if (e > worst) worst = e;
        }
    }
    CHECK(worst < 2e-2f, "golden max abs err %.4f", (double)worst);
    printf("  golden vectors: %d, max |err| = %.6f (val MSE float %.5f / int8 %.5f)\n",
           RG_MLP_N_GOLDEN, (double)worst, (double)RG_MLP_VAL_MSE_FLOAT, (double)RG_MLP_VAL_MSE_INT8);

    /* agreement with the expert it was distilled from */
    double se = 0.0; int n = 0; uint32_t seed = 7;
    for (int i = 0; i < 2000; i++) {
        rg_arm_state_t s; nominal_state(&s);
        s.q[0] = -1.4f + 2.8f * (float)(rg_xorshift32(&seed) % 1000) / 1000.0f;
        s.q[1] = 0.3f + 2.0f * (float)(rg_xorshift32(&seed) % 1000) / 1000.0f;
        float x, y; rg_fk(s.q, &x, &y);
        s.target[0] = x + 0.2f * ((float)(rg_xorshift32(&seed) % 1000) / 1000.0f - 0.5f);
        s.target[1] = y + 0.2f * ((float)(rg_xorshift32(&seed) % 1000) / 1000.0f - 0.5f);
        rg_cmd_t a, e;
        rg_ai_policy(&s, &a); rg_expert_policy(&s, &e);
        se += (double)((a.v[0] - e.v[0]) * (a.v[0] - e.v[0]) + (a.v[1] - e.v[1]) * (a.v[1] - e.v[1]));
        n += 2;
    }
    double rmse = sqrt(se / n);
    CHECK(rmse < 0.15, "AI vs expert joint-velocity RMSE %.3f rad/s", rmse);
    printf("  AI vs expert RMSE = %.4f rad/s over 2000 random states\n", rmse);

    /* NaN sensor input must not make the int8 path produce NaN */
    rg_arm_state_t s; nominal_state(&s); s.dq[0] = NAN;
    rg_cmd_t c; rg_ai_policy(&s, &c);
    CHECK(isfinite(c.v[0]) && isfinite(c.v[1]), "int8 path is NaN-proof");

    uint64_t t0 = rg_now_ns();
    for (int i = 0; i < 20000; i++) { nominal_state(&s); s.q[0] += 1e-5f * (float)i; rg_ai_policy(&s, &c); }
    printf("  MLP inference: %.2f us/call on this host\n", (double)(rg_now_ns() - t0) / 20000.0 / 1000.0);
}

static float closed_loop(void (*pol)(const rg_arm_state_t *, rg_cmd_t *), float seconds, uint32_t *viol)
{
    rg_plant_t p; rg_plant_init(&p);
    const float dt = 0.002f;
    float err_sum = 0.0f; int n = 0;
    *viol = 0;
    for (int i = 0; i < (int)(seconds / dt); i++) {
        rg_arm_state_t s; rg_cmd_t c;
        rg_plant_sense(&p, dt, &s);
        pol(&s, &c);
        rg_env_shield(&s, &c);
        if (rg_env_verify(&s, &c, 0)) (*viol)++;
        rg_plant_step(&p, &c, dt);
        if (p.t > 2.0f) { err_sum += rg_plant_tracking_err(&p); n++; }
    }
    return n ? err_sum / (float)n : 1.0f;
}

static void test_closed_loop(void)
{
    SECTION("closed loop on the simulated arm (10 s figure-8 suturing path)");
    uint32_t v1, v2;
    float e_ai = closed_loop(rg_ai_policy, 10.0f, &v1);
    float e_pd = closed_loop(rg_pd_policy, 10.0f, &v2);
    printf("  mean tracking error: AI %.1f mm, PD %.1f mm\n", (double)e_ai * 1e3, (double)e_pd * 1e3);
    CHECK(e_ai < 0.025f, "AI tracks path (%.1f mm)", (double)e_ai * 1e3);
    CHECK(e_pd < 0.030f, "PD tracks path (%.1f mm)", (double)e_pd * 1e3);
    CHECK(v1 == 0 && v2 == 0, "shielded commands never violate envelope (%u/%u)", v1, v2);
}

static void test_envelope(void)
{
    SECTION("safety envelope: interlocks, reject, shield, safe-stop");
    rg_arm_state_t s; rg_cmd_t c; uint32_t fl;

    nominal_state(&s);
    CHECK(rg_env_state_valid(&s), "nominal state valid");
    CHECK(rg_env_interlock(&s) == RG_SF_NONE, "nominal: no interlock");
    s.estop = 1; CHECK(rg_env_interlock(&s) == RG_SF_ESTOP, "estop"); s.estop = 0;
    s.tau[1] = -13.0f; CHECK(rg_env_interlock(&s) == RG_SF_TORQUE_LIMIT, "torque"); s.tau[1] = 0;
    s.obstacle_m = 0.04f; CHECK(rg_env_interlock(&s) == RG_SF_PROX_STOP, "prox stop"); s.obstacle_m = 1.0f;
    s.q[0] = NAN; CHECK(!rg_env_state_valid(&s), "NaN sensor rejected"); nominal_state(&s);

    c.v[0] = NAN; c.v[1] = 0; c.grip_n = 1; CHECK(rg_env_reject(&c), "NaN proposal rejected");
    c.v[0] = 25.0f; CHECK(rg_env_reject(&c), "divergent proposal rejected");
    c.v[0] = 2.0f;  CHECK(!rg_env_reject(&c), "aggressive-but-sane proposal is clamped, not rejected");

    /* speed clamp keeps direction */
    nominal_state(&s); s.cmd_prev[0] = 3.0f; s.cmd_prev[1] = 1.5f;
    c.v[0] = 3.0f; c.v[1] = 1.5f; c.grip_n = 60.0f;
    fl = rg_env_shield(&s, &c);
    CHECK((fl & RG_CLAMP_VEL) && fabsf(c.v[0] - 1.5f) < 1e-5f && fabsf(c.v[1] - 0.75f) < 1e-5f, "VMAX clamp, direction kept");
    CHECK((fl & RG_CLAMP_GRIP) && c.grip_n == RG_GRIP_MAX, "grip clamp");

    /* speed & separation */
    nominal_state(&s); s.obstacle_m = 0.125f; s.cmd_prev[0] = 1.0f;
    c.v[0] = 1.0f; c.v[1] = 0.0f; c.grip_n = 10;
    fl = rg_env_shield(&s, &c);
    CHECK((fl & RG_CLAMP_PROX) && fabsf(c.v[0] - 0.5f) < 1e-4f, "half speed half-way into the SSM band (%.3f)", (double)c.v[0]);

    /* joint limit */
    nominal_state(&s); s.q[0] = RG_Q1_MAX - 0.01f; s.cmd_prev[0] = 0.5f;
    c.v[0] = 0.5f; c.v[1] = 0.0f; c.grip_n = 10;
    fl = rg_env_shield(&s, &c);
    CHECK((fl & RG_CLAMP_JLIM) && c.v[0] == 0.0f, "no motion into joint limit");
    c.v[0] = -0.01f; c.v[1] = 0.0f; fl = rg_env_shield(&s, &c);
    CHECK(!(fl & RG_CLAMP_JLIM), "motion out of joint limit allowed");

    /* acceleration: speeding up limited, slowing down never limited */
    nominal_state(&s); s.cmd_prev[0] = 0.0f;
    c.v[0] = 1.0f; c.v[1] = 0.0f; c.grip_n = 10;
    fl = rg_env_shield(&s, &c);
    CHECK((fl & RG_CLAMP_ACC) && fabsf(c.v[0] - RG_AMAX * 0.002f) < 1e-5f, "accel limited (%.3f)", (double)c.v[0]);
    s.cmd_prev[0] = 1.2f; c.v[0] = 0.0f; c.v[1] = 0.0f;
    fl = rg_env_shield(&s, &c);
    CHECK(!(fl & RG_CLAMP_ACC) && c.v[0] == 0.0f, "deceleration never limited");
    s.cmd_prev[0] = 1.2f; c.v[0] = -1.0f; c.v[1] = 0.0f;
    fl = rg_env_shield(&s, &c);
    CHECK(c.v[0] <= 0.0f && fabsf(c.v[0]) <= RG_AMAX * 0.002f + 1e-6f, "reversal: stop then ramp");

    /* safe stop */
    nominal_state(&s); s.grip_meas_n = 30.0f;
    rg_env_safe_stop(&s, &c);
    CHECK(c.v[0] == 0 && c.v[1] == 0 && c.grip_n == RG_GRIP_HOLD, "safe-stop zeros motion, holds grip <= HOLD");
    CHECK(rg_env_verify(&s, &c, 1) == 0, "safe-stop passes independent monitor");
}

static void test_router(void)
{
    rg_router_t rt; mock_t mk; rg_request_t rq; rg_response_t o;

    SECTION("router: tier 1 AI serves when healthy");
    setup(&rt, &mk); mk_req(&rq, 1000);
    rg_route(&rt, &rq, &o);
    CHECK(o.tier == RG_TIER_AI && o.failover == RG_FO_NONE && o.deadline_met, "AI served (tier=%u)", o.tier);
    CHECK(mk.calls[1] == 0, "PD not consulted");
    CHECK(mk.budget[0] == (1000000ull - rt.reserve_ns) * 60 / 100, "AI budget = 60%% of usable (%llu)",
          (unsigned long long)mk.budget[0]);

    SECTION("router: AI deadline miss -> PD inside the same deadline");
    setup(&rt, &mk); mk_req(&rq, 1000); mk.result[0] = RG_TX_TIMEOUT;
    rg_route(&rt, &rq, &o);
    CHECK(o.tier == RG_TIER_PD && o.failover == RG_FO_AI_TIMEOUT, "PD took over (tier=%u fo=%u)", o.tier, o.failover);
    CHECK(o.deadline_met && o.latency_us <= 1000, "deadline met (%u us)", o.latency_us);
    CHECK(mk.budget[1] <= 1000000ull - mk.budget[0] - rt.reserve_ns, "PD budget leaves tier-3 reserve");
    CHECK(rt.ai_state == RG_AI_QUARANTINE, "AI quarantined");

    SECTION("router: quarantine costs zero IPC, probation is shadow-only, then re-admission");
    int ai_calls = mk.calls[0];
    rg_route(&rt, &rq, &o);
    CHECK(mk.calls[0] == ai_calls && o.tier == RG_TIER_PD && o.failover == RG_FO_AI_QUARANTINE, "quarantined AI not consulted");
    mk.result[0] = RG_TX_OK;
    g_clock += rt.quarantine_ns;
    rg_route(&rt, &rq, &o);
    CHECK(o.tier == RG_TIER_PD && o.failover == RG_FO_AI_PROBATION && o.ai_probation == 1, "probation: AI shadowed, PD has authority");
    CHECK(mk.budget[0] == rt.probe_ns && rt.probe_ns < (1000000ull - rt.reserve_ns) * 60 / 100,
          "probation re-probe uses the tight probe budget (%llu ns)", (unsigned long long)mk.budget[0]);
    for (uint32_t i = 1; i < rt.probation_n - 1; i++) rg_route(&rt, &rq, &o);
    CHECK(o.tier == RG_TIER_PD, "still PD before N good proposals");
    rg_route(&rt, &rq, &o);
    CHECK(o.tier == RG_TIER_AI && rt.stats.readmissions == 1, "AI re-admitted after %u clean proposals", rt.probation_n);

    SECTION("router: AI crash (ESRCH) -> PD; fault during probation re-quarantines");
    setup(&rt, &mk); mk_req(&rq, 1000); mk.result[0] = RG_TX_DEAD;
    rg_route(&rt, &rq, &o);
    CHECK(o.tier == RG_TIER_PD && o.failover == RG_FO_AI_DEAD, "dead AI -> PD");
    g_clock += rt.quarantine_ns; mk.result[0] = RG_TX_OK;
    rg_route(&rt, &rq, &o);                                   /* probation 1 */
    mk.result[0] = RG_TX_TIMEOUT;
    rg_route(&rt, &rq, &o);
    CHECK(rt.ai_state == RG_AI_QUARANTINE && o.tier == RG_TIER_PD, "probation fault -> quarantine again");

    SECTION("router: NaN / divergent AI output is rejected, not clamped");
    setup(&rt, &mk); mk_req(&rq, 1000); mk.out[0].v[0] = NAN;
    rg_route(&rt, &rq, &o);
    CHECK(o.tier == RG_TIER_PD && o.failover == RG_FO_AI_ENVELOPE, "NaN -> PD");
    setup(&rt, &mk); mk_req(&rq, 1000); mk.out[0].v[1] = -40.0f;
    rg_route(&rt, &rq, &o);
    CHECK(o.tier == RG_TIER_PD && o.failover == RG_FO_AI_ENVELOPE && rt.stats.ai_envelope == 1, "divergent -> PD");

    SECTION("router: both tiers fail -> tier 3 safe-stop, still on time");
    setup(&rt, &mk); mk_req(&rq, 1000); mk.result[0] = RG_TX_TIMEOUT; mk.result[1] = RG_TX_TIMEOUT;
    rg_route(&rt, &rq, &o);
    CHECK(o.tier == RG_TIER_SAFE_STOP && o.safety_fault == RG_SF_BOTH_TIERS_FAIL, "safe-stop (sf=0x%x)", o.safety_fault);
    CHECK(o.cmd.v[0] == 0.0f && o.cmd.v[1] == 0.0f && o.deadline_met, "zero velocity within deadline (%u us)", o.latency_us);
    setup(&rt, &mk); mk_req(&rq, 1000); mk.result[0] = RG_TX_DEAD; mk.result[1] = RG_TX_DEAD;
    rg_route(&rt, &rq, &o);
    CHECK(o.tier == RG_TIER_SAFE_STOP && o.failover == RG_FO_AI_DEAD, "both dead -> safe-stop");
    setup(&rt, &mk); mk_req(&rq, 1000); mk.result[0] = RG_TX_TIMEOUT; mk.out[1].grip_n = NAN;
    rg_route(&rt, &rq, &o);
    CHECK(o.tier == RG_TIER_SAFE_STOP && rt.stats.pd_envelope == 1, "PD garbage -> safe-stop");

    SECTION("router: interlocks bypass workers; E-stop / collision latch until ack");
    setup(&rt, &mk); mk_req(&rq, 1000); rq.state.estop = 1;
    rg_route(&rt, &rq, &o);
    CHECK(o.tier == RG_TIER_SAFE_STOP && o.safety_fault == RG_SF_ESTOP && mk.calls[0] == 0 && mk.calls[1] == 0,
          "E-stop: no worker consulted");
    rq.state.estop = 0;
    rg_route(&rt, &rq, &o);
    CHECK(o.tier == RG_TIER_SAFE_STOP && o.safety_fault == RG_SF_LATCHED && o.latched, "latched after E-stop release");
    rg_router_ack(&rt);
    rg_route(&rt, &rq, &o);
    CHECK(o.tier == RG_TIER_AI, "resumes after operator ack");
    rq.state.tau[0] = 15.0f;
    rg_route(&rt, &rq, &o);
    CHECK(o.safety_fault == RG_SF_TORQUE_LIMIT, "collision torque -> safe-stop");
    rq.state.tau[0] = 0.0f; rg_route(&rt, &rq, &o);
    CHECK(o.safety_fault == RG_SF_LATCHED, "collision latches");
    rg_router_ack(&rt);
    rq.state.obstacle_m = 0.03f; rg_route(&rt, &rq, &o);
    CHECK(o.safety_fault == RG_SF_PROX_STOP, "human too close -> protective stop");
    rq.state.obstacle_m = 1.0f; rg_route(&rt, &rq, &o);
    CHECK(o.tier == RG_TIER_AI, "protective stop auto-resumes (not latched)");
    rq.state.q[1] = INFINITY; rg_route(&rt, &rq, &o);
    CHECK(o.safety_fault == RG_SF_SENSOR_INVALID, "invalid sensor frame -> safe-stop");

    SECTION("router: budget edge cases");
    setup(&rt, &mk); mk_req(&rq, 100);
    rg_route(&rt, &rq, &o);
    CHECK(o.tier == RG_TIER_SAFE_STOP && o.safety_fault == RG_SF_NO_BUDGET, "deadline < reserve -> safe-stop");
    mk_req(&rq, 0); rg_route(&rt, &rq, &o);
    CHECK(o.safety_fault == RG_SF_BAD_REQUEST && !o.deadline_met, "zero deadline rejected");

    SECTION("router: one-shot crash injection, audit ring, fault validation");
    setup(&rt, &mk); mk_req(&rq, 1000);
    rg_fault_req_t f; memset(&f, 0, sizeof f);
    f.target = RG_TARGET_AI; f.fault.mode = RG_FAULT_CRASH;
    CHECK(rg_router_set_fault(&rt, &f) == 0, "set crash");
    rg_route(&rt, &rq, &o);
    CHECK(mk.last_fault[0] == RG_FAULT_CRASH && rt.fault[0].mode == RG_FAULT_NONE, "crash delivered once then cleared");
    f.fault.mode = 99; CHECK(rg_router_set_fault(&rt, &f) != 0, "bad fault mode rejected");
    f.fault.mode = RG_FAULT_NONE; f.target = 7; CHECK(rg_router_set_fault(&rt, &f) != 0, "bad target rejected");
    uint64_t before = rt.audit.total;
    for (int i = 0; i < 100; i++) { rq.state.estop = (uint32_t)(i & 1); rg_router_ack(&rt); rg_route(&rt, &rq, &o); }
    CHECK(rt.audit.total > before + RG_AUDIT_N, "audit ring wraps (%llu events)", (unsigned long long)rt.audit.total);
    CHECK(rt.stats.requests == 101, "request counter");
}

static void test_host_backend(void)
{
    SECTION("host backend: real policies + emulated QNX timeouts/crash/restart, 500 Hz closed loop (4 s)");
    char err[128];
    rg_client_t *c = rg_client_open(err, sizeof err);
    CHECK(c != NULL, "client open: %s", err);
    if (!c) return;
    rg_plant_t p; rg_plant_init(&p);
    const float dt = 0.002f;
    uint32_t viol = 0, misses = 0, maxlat = 0, tiers[4] = { 0 }, seq = 0;
    for (int phase = 0; phase < 5; phase++) {
        switch (phase) {
        case 1: rg_client_fault(c, RG_TARGET_AI, RG_FAULT_HANG, 5000, 0); break;
        case 2: rg_client_fault(c, RG_TARGET_AI, RG_FAULT_NONE, 0, 0);
                rg_client_fault(c, RG_TARGET_AI, RG_FAULT_CRASH, 0, 0); break;
        case 3: rg_client_fault(c, RG_TARGET_PD, RG_FAULT_HANG, 5000, 0);
                rg_client_fault(c, RG_TARGET_AI, RG_FAULT_DIVERGE, 0, 0); break;
        case 4: rg_client_fault(c, RG_TARGET_PD, RG_FAULT_NONE, 0, 0);
                rg_client_fault(c, RG_TARGET_AI, RG_FAULT_NONE, 0, 0); break;
        default: break;
        }
        uint32_t ptiers[4] = { 0 };
        uint64_t next = rg_now_ns();
        for (int i = 0; i < 400; i++) {
            next += 2000000ull;                      /* real 500 Hz pacing */
            rg_sleep_until(next);
            rg_request_t rq; rg_response_t o;
            memset(&rq, 0, sizeof rq);
            rq.version = RG_PROTOCOL_VERSION; rq.seq = seq++; rq.deadline_us = 1500;
            rg_plant_sense(&p, dt, &rq.state);
            if (rg_client_submit(c, &rq, &o) != 0) { viol++; continue; }
            if (rg_env_verify(&rq.state, &o.cmd, o.tier == RG_TIER_SAFE_STOP)) viol++;
            if (!o.deadline_met) misses++;
            if (o.latency_us > maxlat) maxlat = o.latency_us;
            tiers[o.tier]++; ptiers[o.tier]++;
            rg_plant_step(&p, &o.cmd, dt);
        }
        static const char *names[] = { "nominal", "AI hang", "AI crash", "AI diverge + PD hang", "recovered" };
        printf("  phase %-22s AI %3u  PD %3u  STOP %3u\n", names[phase], ptiers[1], ptiers[2], ptiers[3]);
        if (phase == 0) CHECK(ptiers[RG_TIER_AI] == 400, "nominal: AI holds authority");
        if (phase == 1) CHECK(ptiers[RG_TIER_PD] >= 399, "AI hang: PD serves");
        if (phase == 2) CHECK(ptiers[RG_TIER_PD] >= 200 && ptiers[RG_TIER_SAFE_STOP] == 0, "AI crash: PD serves, no stop");
        if (phase == 3) CHECK(ptiers[RG_TIER_SAFE_STOP] >= 399, "both bad: safe-stop");
        if (phase == 4) CHECK(ptiers[RG_TIER_AI] > 100, "AI re-admitted after recovery (%u)", ptiers[1]);
    }
    printf("  totals: AI %u PD %u STOP %u | misses %u | max router latency %u us | envelope violations %u\n",
           tiers[1], tiers[2], tiers[3], misses, maxlat, viol);
    CHECK(viol == 0, "zero unsafe commands applied");
    CHECK(misses <= 20, "deadline misses on a non-RT host (Linux/WSL2) <= 1%%: %u / 2000", misses);
    rg_client_close(c);
}

int main(void)
{
    printf("ReflexGate host test suite (protocol v%x)\n", RG_PROTOCOL_VERSION);
    test_kinematics();
    test_mlp();
    test_closed_loop();
    test_envelope();
    test_router();
    test_host_backend();
    printf("\nRESULT: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
