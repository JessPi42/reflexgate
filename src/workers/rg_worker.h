/* rg_worker.h - shared main loop for the two policy worker processes (QNX). */
#ifndef RG_WORKER_H
#define RG_WORKER_H
#include "rg_protocol.h"

typedef void (*rg_policy_fn)(const rg_arm_state_t *s, rg_cmd_t *out);

int rg_worker_main(int argc, char **argv, const char *progname,
                   const char *default_name, int default_prio, rg_policy_fn policy);
#endif
