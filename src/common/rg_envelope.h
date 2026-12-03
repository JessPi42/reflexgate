/*
 * rg_envelope.h - Tier-3 hardware safety envelope. Lives INSIDE reflexgate_d:
 * no IPC, no allocation, no floating-point loops, bounded time. Every command
 * that leaves the router passed through here, whatever tier proposed it.
 */
#ifndef RG_ENVELOPE_H
#define RG_ENVELOPE_H
#include <stdint.h>
#include "rg_protocol.h"

/* 1 if every sensor field is finite and physically plausible. */
int      rg_env_state_valid(const rg_arm_state_t *s);

/* Interlocks checked BEFORE consulting any policy: E-stop, collision torque,
 * protective separation distance. Returns RG_SF_* (RG_SF_NONE = clear). */
uint32_t rg_env_interlock(const rg_arm_state_t *s);

/* 1 = proposal is garbage and must be rejected outright (NaN/Inf, or far
 * outside the envelope: the policy is broken, not merely aggressive). */
int      rg_env_reject(const rg_cmd_t *c);

/* Shield an accepted proposal in place; returns RG_CLAMP_* flags.
 * Order: grip limit, speed limit (direction-preserving), speed & separation
 * scale-down, joint-limit motion removal, acceleration limit (deceleration
 * is never limited, so the shield can only ever make motion slower). */
uint32_t rg_env_shield(const rg_arm_state_t *s, rg_cmd_t *c);

/* Deterministic safe-stop: zero joint velocity, gripper holds what it has
 * (never drops an instrument/tissue) but never above RG_GRIP_HOLD. */
void     rg_env_safe_stop(const rg_arm_state_t *s, rg_cmd_t *c);

/* Independent post-condition monitor (used by tests and the demo plant to
 * prove no unsafe command was ever applied). Returns 0 if c is safe for s,
 * otherwise a bitmask of RG_CLAMP_* conditions it violates. */
uint32_t rg_env_verify(const rg_arm_state_t *s, const rg_cmd_t *c, int must_stop);

#endif
