/*
 * rg_client.h - client API for ReflexGate.
 *
 * QNX 8.0 build:  open("/dev/reflexgate") + devctl() to reflexgate_d.
 * host build:     the SAME router core (rg_router.c) and the SAME policies run
 *                 in-process behind an emulated worker transport, so the demo,
 *                 the benchmark and the tests work on a Linux box unchanged.
 * All functions return 0 or an errno value.
 */
#ifndef RG_CLIENT_H
#define RG_CLIENT_H
#include <stddef.h>
#include <stdint.h>
#include "rg_protocol.h"

typedef struct rg_client rg_client_t;

rg_client_t *rg_client_open(char *err, size_t errlen);
void         rg_client_close(rg_client_t *c);
int          rg_client_submit(rg_client_t *c, const rg_request_t *req, rg_response_t *resp);
int          rg_client_stats(rg_client_t *c, rg_stats_t *s);
int          rg_client_audit(rg_client_t *c, rg_audit_t *a);
int          rg_client_fault(rg_client_t *c, uint32_t target, uint32_t mode,
                             uint32_t param_us, uint32_t pct);
int          rg_client_ack(rg_client_t *c);
int          rg_client_reset_stats(rg_client_t *c);
const char  *rg_client_backend(void);

#endif
