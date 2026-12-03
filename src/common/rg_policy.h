/*
 * rg_policy.h - the two trajectory policies ReflexGate arbitrates between.
 *
 *  Tier 1  rg_ai_policy()   int8-quantized 8-48-48-3 MLP (behaviour-cloned,
 *                           see tools/train_policy.py). Smooth, human-aware,
 *                           but a black box: untrusted by design.
 *  Tier 2  rg_pd_policy()   classical joint-space PD / impedance controller on
 *                           an analytic IK set-point. Boring, provable, bounded.
 *
 * Both are pure, allocation-free, bounded-time functions so they can run in
 * a SCHED_FIFO worker (QNX) or inside the host unit tests unchanged.
 */
#ifndef RG_POLICY_H
#define RG_POLICY_H
#include "rg_protocol.h"

#define RG_AI_FEATURES 8

void rg_ai_features(const rg_arm_state_t *s, float f[RG_AI_FEATURES]);
void rg_mlp_forward(const float in[RG_AI_FEATURES], float out[3]);
void rg_ai_policy(const rg_arm_state_t *s, rg_cmd_t *out);

/* PD gains: v = Kp*(q_ik - q) - Kd*dq, grip = request. */
#define RG_PD_KP 8.0f
#define RG_PD_KD 0.30f
void rg_pd_policy(const rg_arm_state_t *s, rg_cmd_t *out);

/* Reference "expert" the MLP was distilled from (tests/benchmarks only). */
void rg_expert_policy(const rg_arm_state_t *s, rg_cmd_t *out);

/* Demo fault injection on a worker's OUTPUT (NaN / divergence). Timing faults
 * (jitter / hang / crash) are applied by the worker process itself. */
void rg_fault_apply_output(const rg_fault_t *f, rg_cmd_t *cmd);

#endif
