/*
 * rg_worker.c - policy worker process skeleton (QNX 8.0).
 *
 *   MsgReceive -> [fault injection] -> policy() -> MsgReply
 *
 * Real-time hygiene: SCHED_FIFO base priority, mlockall. While serving a
 * request the thread runs at the SENDER's priority (QNX priority inheritance
 * through message passing), so base priority only matters when idle.
 *
 * Fault injection (demo/test; compile out with -DRG_NO_FAULT_INJECTION):
 *   per request, from reflexgate_d (rg_ctl fault ... / dashboard keys), or
 *   locally from the command line / signals:
 *     -l us     constant extra inference latency
 *     -j us     latency spike size        -p pct  spike probability (default 25)
 *     -H us     hang: stall this long on every request
 *     -N        emit NaN outputs          -D      emit divergent outputs
 *     SIGUSR1   toggle 3 ms / 30 % latency spikes
 *     SIGUSR2   toggle divergent (OOD) outputs
 */
#ifndef __QNX__
#error "rg_worker.c is the QNX worker process; host tests use rg_client_host.c"
#endif
#include <errno.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/neutrino.h>
#include <sys/dispatch.h>

#include "rg_worker.h"
#include "rg_worker_chan.h"
#include "rg_policy.h"
#include "rg_time.h"
#include "rg_rt.h"
#include "rg_log.h"

static volatile sig_atomic_t g_sig_jitter;
static volatile sig_atomic_t g_sig_diverge;

static void on_usr1(int sig) { (void)sig; g_sig_jitter  = !g_sig_jitter;  }
static void on_usr2(int sig) { (void)sig; g_sig_diverge = !g_sig_diverge; }

static void usage(const char *p)
{
    fprintf(stderr,
        "usage: %s [-v] [-n name] [-P prio] [-l latency_us] [-j spike_us] [-p pct]\n"
        "          [-H hang_us] [-N] [-D]\n"
        "  signals: SIGUSR1 toggles latency spikes, SIGUSR2 toggles divergent output\n", p);
}

int rg_worker_main(int argc, char **argv, const char *progname,
                   const char *default_name, int default_prio, rg_policy_fn policy)
{
    const char *name = default_name;
    int prio = default_prio, verbose = 0, opt;
    rg_fault_t local;
    uint32_t base_lat_us = 0, rng = (uint32_t)getpid() * 2654435761u;

    memset(&local, 0, sizeof local);
    local.pct = 25;
    while ((opt = getopt(argc, argv, "vn:P:l:j:p:H:NDh")) != -1) {
        switch (opt) {
        case 'v': verbose = 1; break;
        case 'n': name = optarg; break;
        case 'P': prio = atoi(optarg); break;
        case 'l': base_lat_us = (uint32_t)strtoul(optarg, NULL, 0); break;
        case 'j': local.mode = RG_FAULT_JITTER; local.param_us = (uint32_t)strtoul(optarg, NULL, 0); break;
        case 'p': local.pct = (uint32_t)strtoul(optarg, NULL, 0); break;
        case 'H': local.mode = RG_FAULT_HANG; local.param_us = (uint32_t)strtoul(optarg, NULL, 0); break;
        case 'N': local.mode = RG_FAULT_NAN; break;
        case 'D': local.mode = RG_FAULT_DIVERGE; break;
        default:  usage(argv[0]); return EXIT_FAILURE;
        }
    }
    rg_log_init(progname, verbose);

    struct sigaction sa;
    memset(&sa, 0, sizeof sa);
    sigemptyset(&sa.sa_mask);
    sa.sa_handler = on_usr1; sigaction(SIGUSR1, &sa, NULL);
    sa.sa_handler = on_usr2; sigaction(SIGUSR2, &sa, NULL);

    int rc = rg_rt_fifo(prio);
    if (rc != EOK) RG_LOGF(RG_LOG_WARN, "SCHED_FIFO %d failed: %s", prio, strerror(rc));
    if (rg_rt_lock() != 0) RG_LOGF(RG_LOG_WARN, "mlockall failed (continuing)");

    name_attach_t *att = rg_worker_attach(name);
    if (att == NULL) { perror("rg_worker_attach/name_attach"); return EXIT_FAILURE; }
    RG_LOGF(RG_LOG_INFO, "%s up: /dev/name/local/%s chid=%d prio=%d", progname, name, att->chid, prio);
    if (!verbose)
        fprintf(stderr, "%s: serving /dev/name/local/%s (SCHED_FIFO %d)\n", progname, name, prio);

    rg_worker_rxbuf_t rx;
    for (;;) {
        rcvid_t rcvid = MsgReceive(att->chid, &rx, sizeof rx, NULL);
        if (rcvid == -1) {
            if (errno == EINTR) continue;            /* signal toggled a fault */
            perror("MsgReceive");
            break;
        }
        if (rg_worker_handle_system(rcvid, &rx))
            continue;

        const uint64_t t0 = rg_now_ns();
        rg_fault_t f = rx.work.fault;                /* router-injected wins */
        if (f.mode == RG_FAULT_NONE) {
            f = local;
            if (g_sig_jitter)  { f.mode = RG_FAULT_JITTER; f.param_us = 3000; f.pct = 30; }
            if (g_sig_diverge) { f.mode = RG_FAULT_DIVERGE; }
        }

        rg_worker_reply_t rep;
        memset(&rep, 0, sizeof rep);
        policy(&rx.work.state, &rep.cmd);

        uint32_t stall_us = base_lat_us;
#ifndef RG_NO_FAULT_INJECTION
        switch (f.mode) {
        case RG_FAULT_CRASH:
            RG_LOGF(RG_LOG_ERR, "%s: injected CRASH (SIGKILL self) seq=%u", progname, rx.work.seq);
            kill(getpid(), SIGKILL);                 /* router sees ESRCH */
            break;
        case RG_FAULT_HANG:
            stall_us += f.param_us ? f.param_us : 500000u;
            break;
        case RG_FAULT_JITTER:
            if (rg_xorshift32(&rng) % 100u < (f.pct ? f.pct : 25u))
                stall_us += f.param_us ? f.param_us : 3000u;
            break;
        default:
            rg_fault_apply_output(&f, &rep.cmd);
            break;
        }
#else
        (void)f; (void)rng;
#endif
        if (stall_us) rg_sleep_us(stall_us);

        rep.status    = 0;
        rep.worker_us = (uint32_t)((rg_now_ns() - t0) / 1000u);
        /* If the router already timed out and dropped us, this fails: fine. */
        MsgReply(rcvid, EOK, &rep, sizeof rep);
    }
    name_detach(att, 0);
    return EXIT_FAILURE;
}
