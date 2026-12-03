/*
 * rg_worker_chan.h - QNX 8.0 worker channel that reflexgate_d can time out.
 *
 * Why not plain name_attach(NULL, ...)? QNX 8.0 creates that channel with
 * _NTO_CHF_UNBLOCK: once the worker has MsgReceive()d a request, the client's
 * TimerTimeout() no longer unblocks it; the kernel only sends the worker an
 * unblock pulse and waits for it to reply. A hung AI worker would then hang
 * the safety router. So we create the channel WITHOUT _NTO_CHF_UNBLOCK, wrap
 * it with dispatch_create_channel() and hand that dpp to name_attach().
 * (Identical pattern to qnx-skeleton/src/common/worker_chan.h, proven on target.)
 *
 * APIs: ChannelCreate, ChannelDestroy, dispatch_create_channel, name_attach,
 *       MsgReply, MsgError, ConnectDetach.
 */
#ifndef RG_WORKER_CHAN_H
#define RG_WORKER_CHAN_H
#ifndef __QNX__
#error "QNX-only header"
#endif
#include <errno.h>
#include <sys/neutrino.h>
#include <sys/iofunc.h>
#include <sys/dispatch.h>
#include "rg_protocol.h"

typedef union {
    uint16_t        type;
    struct _pulse   pulse;
    rg_worker_msg_t work;
} rg_worker_rxbuf_t;

static inline name_attach_t *rg_worker_attach(const char *name)
{
    /* _NTO_CHF_DISCONNECT: pulse when reflexgate_d detaches, so we can
     * ConnectDetach its scoid. Deliberately NO _NTO_CHF_UNBLOCK. */
    int chid = ChannelCreate(_NTO_CHF_DISCONNECT);
    if (chid == -1) return NULL;
    dispatch_t *dpp = dispatch_create_channel(chid, 0);
    if (dpp == NULL) { ChannelDestroy(chid); return NULL; }
    return name_attach(dpp, name, 0);
}

/* Non-work traffic every name_attach() server sees. 1 = consumed. */
static inline int rg_worker_handle_system(rcvid_t rcvid, rg_worker_rxbuf_t *rx)
{
    if (rcvid == 0) {                                /* pulse */
        if (rx->pulse.code == _PULSE_CODE_DISCONNECT)
            ConnectDetach(rx->pulse.scoid);
        return 1;
    }
    if (rx->type == _IO_CONNECT) {                   /* from name_open() */
        MsgReply(rcvid, EOK, NULL, 0);
        return 1;
    }
    if (rx->type <= _IO_MAX) {
        MsgError(rcvid, ENOSYS);
        return 1;
    }
    if (rx->type == RG_MSG_PING) {
        MsgReply(rcvid, EOK, NULL, 0);
        return 1;
    }
    if (rx->type != RG_MSG_WORK) {
        MsgError(rcvid, EINVAL);
        return 1;
    }
    return 0;
}
#endif
