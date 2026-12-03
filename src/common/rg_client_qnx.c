/*
 * rg_client_qnx.c - QNX 8.0 client transport: POSIX open() + devctl() on
 * /dev/reflexgate. devctl(fd, dcmd, data, nbytes, &info) is the exact
 * signature the qnx-skeleton gate_client used on target. The node is mode
 * 0666, so no root / sudo is needed for clients.
 */
#ifndef __QNX__
#error "rg_client_qnx.c is the QNX transport; the host build uses rg_client_host.c"
#endif
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <devctl.h>
#include "rg_client.h"

struct rg_client { int fd; };

const char *rg_client_backend(void) { return "qnx:" RG_RESMGR_PATH; }

rg_client_t *rg_client_open(char *err, size_t errlen)
{
    int fd = open(RG_RESMGR_PATH, O_RDWR);
    if (fd == -1) {
        if (err) snprintf(err, errlen, "open %s: %s (is reflexgate_d running?)",
                          RG_RESMGR_PATH, strerror(errno));
        return NULL;
    }
    rg_client_t *c = malloc(sizeof *c);
    if (c == NULL) { close(fd); if (err) snprintf(err, errlen, "out of memory"); return NULL; }
    c->fd = fd;
    return c;
}

void rg_client_close(rg_client_t *c)
{
    if (c) { close(c->fd); free(c); }
}

int rg_client_submit(rg_client_t *c, const rg_request_t *req, rg_response_t *resp)
{
    rg_devctl_t d;
    memset(&d, 0, sizeof d);
    d.req = *req;
    int rc = devctl(c->fd, RG_DEVCTL_SUBMIT, &d, sizeof d, NULL);
    if (rc == 0) *resp = d.resp;            /* devctl returns EOK (0) or an errno */
    return rc;
}

int rg_client_stats(rg_client_t *c, rg_stats_t *s)
{
    return devctl(c->fd, RG_DEVCTL_STATS, s, sizeof *s, NULL);
}

int rg_client_audit(rg_client_t *c, rg_audit_t *a)
{
    return devctl(c->fd, RG_DEVCTL_AUDIT, a, sizeof *a, NULL);
}

int rg_client_fault(rg_client_t *c, uint32_t target, uint32_t mode, uint32_t param_us, uint32_t pct)
{
    rg_fault_req_t f;
    memset(&f, 0, sizeof f);
    f.target = target;
    f.fault.mode = mode;
    f.fault.param_us = param_us;
    f.fault.pct = pct;
    return devctl(c->fd, RG_DEVCTL_FAULT, &f, sizeof f, NULL);
}

int rg_client_ack(rg_client_t *c)
{
    return devctl(c->fd, RG_DEVCTL_ACK, NULL, 0, NULL);
}

int rg_client_reset_stats(rg_client_t *c)
{
    return devctl(c->fd, RG_DEVCTL_RESET_STATS, NULL, 0, NULL);
}
