/*
 * rg_policy_pd.c - Tier 2: classical PD / impedance backup controller
 * (QNX 8.0 process). Analytic IK set-point + joint-space PD, bounded time,
 * no learned parameters. Takes authority whenever the AI misses its kernel-
 * enforced deadline, crashes, or proposes something outside the envelope.
 *
 *   rg_policy_pd [-v] [-n reflexgate_pd] [-P 35] [-H us] ...
 */
#include "rg_worker.h"
#include "rg_policy.h"

int main(int argc, char **argv)
{
    return rg_worker_main(argc, argv, "rg_policy_pd", RG_WORKER_PD, 35, rg_pd_policy);
}
