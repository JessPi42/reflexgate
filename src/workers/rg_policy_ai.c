/*
 * rg_policy_ai.c - Tier 1: AI trajectory policy worker (QNX 8.0 process).
 * Runs the int8-quantized 8-48-48-3 MLP (rg_policy.c / rg_mlp_weights.h).
 * UNTRUSTED by design: lower base priority, no access to actuators (see
 * secpol/reflexgate.secpol), every output is checked by reflexgate_d.
 *
 *   rg_policy_ai [-v] [-n reflexgate_ai] [-P 20] [-l us] [-j us] [-p pct] [-H us] [-N] [-D]
 */
#include "rg_worker.h"
#include "rg_policy.h"

int main(int argc, char **argv)
{
    return rg_worker_main(argc, argv, "rg_policy_ai", RG_WORKER_AI, 20, rg_ai_policy);
}
