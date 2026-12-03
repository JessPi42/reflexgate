# QNX 8.0 cross-compile compatibility audit

Every QNX-only header, type and call in ReflexGate, and why we expect it to compile cleanly with
`qcc -Vgcc_ntox86_64 -std=gnu11 -Wall -Wextra -D_QNX_SOURCE` on SDP 8.0.

**Provenance key**
- **S**: identical call/signature in `qnx-skeleton`, which built warning-free with `qcc` and ran on a QNX 8.0 QEMU target (gatekeeper, workers, bench, gate_client).
- **D**: checked against the QNX SDP 8.0 online docs (qnx.com/developers/docs/8.0).
- **P**: plain POSIX/C11, available in QNX 8.0 libc.

| Header / API | Used in | Prov. |
|---|---|---|
| `<sys/iofunc.h> <sys/resmgr.h> <sys/dispatch.h>`: `dispatch_create`, `resmgr_attach(dpp,&rattr,path,_FTYPE_ANY,0,&cf,&iof,&attr)`, `iofunc_func_init(_RESMGR_CONNECT_NFUNCS,…,_RESMGR_IO_NFUNCS,…)`, `iofunc_attr_init(&attr, S_IFNAM\|0666, NULL, NULL)`, `iofunc_devctl_default`, `_RESMGR_DEFAULT`, `_RESMGR_PTR`, `dispatch_context_alloc`, `dispatch_block`, `dispatch_handler`, `resmgr_attr_t{nparts_max,msg_max_size}`, `RESMGR_OCB_T`, `io_devctl_t`, `_IO_INPUT_PAYLOAD`, `_IO_OUTPUT_PAYLOAD` | `reflexgate_d.c` | S |
| `<sys/neutrino.h>`: `MsgSend` (returns `long`), `MsgReceive` (returns `rcvid_t`), `MsgReply`, `MsgError`, `ChannelCreate(_NTO_CHF_DISCONNECT)`, `ChannelDestroy`, `ConnectDetach`, `struct _pulse`, `_PULSE_CODE_DISCONNECT`, `TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_SEND\|_NTO_TIMEOUT_REPLY, &ev, &timeout, NULL)` | `reflexgate_d.c`, `rg_worker.c`, `rg_worker_chan.h` | S |
| `<sys/siginfo.h>`: `SIGEV_UNBLOCK_INIT` | `reflexgate_d.c` | S |
| `dispatch_create_channel(chid,0)`, `name_attach(dpp,name,0)`, `name_detach`, `name_open(name,0)`, `name_close`, `name_attach_t::chid` | `rg_worker_chan.h`, `rg_worker.c`, `reflexgate_d.c` | S |
| `<sys/iomsg.h>`: `_IO_MAX`, `_IO_CONNECT` | `rg_protocol.h`, `rg_worker_chan.h` | S |
| `<devctl.h>`: `devctl(fd,dcmd,data,nbytes,NULL)`, `_DCMD_MISC`, `__DIOTF`, `__DIOF` | `rg_protocol.h`, `rg_client_qnx.c` | S |
| `<devctl.h>`: `__DIOT(class,cmd,type)`, `__DION(class,cmd)` | `RG_DEVCTL_FAULT`, `RG_DEVCTL_ACK`, `RG_DEVCTL_RESET_STATS` | D (`devctl()` reference: "Device-control commands") |
| `<sys/slog2.h>`: `slog2_buffer_set_config_t`, `slog2_register`, `slog2f`, `SLOG2_INFO/WARNING/ERROR`; link `-lslog2` | `rg_log.h` | S |
| `pthread_setschedparam(SCHED_FIFO)`, `pthread_attr_setinheritsched/schedpolicy/schedparam`, `mlockall(MCL_CURRENT\|MCL_FUTURE)`, `clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME)`, `sysconf(_SC_NPROCESSORS_ONLN)` | `rg_rt.h`, `rg_time.h`, `rg_bench.c` | S |
| `pthread_mutexattr_setprotocol(PTHREAD_PRIO_INHERIT)` | `rg_rt.h` | P |
| `sigaction`, `kill(getpid(), SIGKILL)`, `termios` (`ICANON`, `ECHO`, `VMIN`, `VTIME`), `poll`, `read` | `rg_worker.c`, `rg_sim_demo.c` | P |
| `tanhf floorf sinf cosf atan2f acosf sqrtf hypotf expf isfinite NAN`; link `-lm` | policies, plant | P (`-lm` as in S) |
| errno values `ETIMEDOUT ESRCH EBADF ENOENT EPIPE EPROTO EPERM ENOSYS EINVAL EOK` | router/resmgr | S/P |

**Deliberate differences from the skeleton**
- The resmgr node mode is `0666` instead of `0660`. It's the same `iofunc_attr_init` call, so clients don't need `sudo`.
- No `-Wno-unused-parameter`. The code is clean under plain `-Wall -Wextra`.
- `struct pollfd` is initialised with designated initialisers, because POSIX doesn't fix the field order.
- `devctl()`'s return value is compared with `0` (that's `EOK`) in client code. `EOK` comes from QNX `<errno.h>`, so this doesn't depend on include order.

**Automated pre-flight (`make qnxcheck`)**: every QNX translation unit is compiled with
`-D__QNX__ -O2 -Wall -Wextra -Werror` against `tools/qnx-mock` stand-in headers, both with and
without `-DRG_NO_FAULT_INJECTION`. Each QNX program is then linked from the exact source list the
`qcc` rules use, against link-only stubs. That catches missing objects and undefined symbols.
The mock headers mirror only the signatures listed above. They don't replace the real `qcc`
build, which is the final check.
