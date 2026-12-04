# ReflexGate

**Robotics & Medical, QNX Global Hackathon 2026.** ReflexGate is a QNX 8.0 actuator router that uses bounded worker timeouts and safety checks. The demo uses a simulated robot arm to exercise controller failover and operator recovery.

> The AI proposes motion. ReflexGate checks the proposal and can switch to a
> backup controller or issue a local safe stop when a worker fails.

![ReflexGate dashboard: AI crashed, PD backup in control](docs/img/03_ai_crash_pd.png)

## The problem

Learned motion policies are smooth and adaptive, but they're also black boxes with
unbounded worst-case latency and no guarantees about their outputs. In a surgical or
cobot cell, one late command, a single NaN, or one out-of-distribution output is a
patient-safety event. Hospitals and integrators can't certify "usually fast, usually sane."

## The solution

ReflexGate is a QNX resource manager, `/dev/reflexgate`. In the 500 Hz demo, the
control loop submits a sensor frame with a 1 ms router-service deadline. The router
checks commands against the safety envelope and selects one of three control tiers.

```
  control loop / HMI (any user: node is 0666)
      │ open("/dev/reflexgate") + devctl(RG_DEVCTL_SUBMIT, {sensor frame, deadline_us})
      ▼
┌──────────────────────── reflexgate_d  (resmgr, SCHED_FIFO 50, mlockall) ─────────────────────┐
│ 0  sensor validity + hardware interlocks: E-stop · collision torque · human < 5 cm           │
│        └─ tripped ─────────────────────────────────────────────────────────┐                 │
│ 1  TIER 1  MsgSend ──► rg_policy_ai   TimerTimeout(SEND|REPLY) = 60% budget│                 │
│        │ ETIMEDOUT / ESRCH / EBADF / NaN / |v|>3·Vmax  → quarantine AI     │                 │
│ 2  TIER 2  MsgSend ──► rg_policy_pd   TimerTimeout = remaining − reserve   │                 │
│        │ fails too                                                         ▼                 │
│ 3  TIER 3  SAFE-STOP: v = 0, grip holds ≤ 15 N, auditable fault code (local, no IPC)         │
│ ─► ENVELOPE SHIELD on whatever was accepted: Vmax · accel (bumpless handover) ·              │
│    speed & separation · joint limits · grip force                                            │
│ ─► edge-triggered audit ring (RG_DEVCTL_AUDIT) + slog2                                       │
└───────────┬─────────────────────────────────────────┬────────────────────────────────────────┘
            ▼                                         ▼
  rg_policy_ai (UNTRUSTED, FIFO 20)          rg_policy_pd (FIFO 35)
  int8 8-48-48-3 MLP, behaviour-cloned       analytic IK + joint-space PD/impedance
  /dev/name/local/reflexgate_ai              /dev/name/local/reflexgate_pd
            ▲                                         ▲
            └──── QPLMS: launch order, FIFO priority, secpol type, RESTART on crash ────┘
```

### The three tiers

| Tier | Where | What it is | Takes over when |
|---|---|---|---|
| **1 `AI_PRIMARY`** | `rg_policy_ai` process | A real **int8-quantized MLP** (8→48→48→3, 2,832 int8 weights, int32 accumulate). It was behaviour-cloned from a damped-least-squares, human-aware expert ([`tools/train_policy.py`](tools/train_policy.py)). It proposes `(v_θ1, v_θ2, grip_force)`. | Always first, while it holds authority |
| **2 `PD_BACKUP`** | `rg_policy_pd` process | A classical joint-space **PD/impedance controller** on an analytic IK set-point. Bounded time, nothing learned. | The AI misses its kernel-enforced deadline, crashes (`ESRCH`/`EBADF`), outputs NaN/Inf, diverges past 3×Vmax, or is in quarantine/probation |
| **3 `SAFE_STOP`** | inside `reflexgate_d` | A deterministic stop. Velocity goes to 0 and the gripper **holds** (up to 15 N, so it never drops a needle). The response carries an auditable fault code. | Both tiers fail, or an interlock trips: E-stop, collision torque over 12 N·m, a human within 5 cm, or an invalid sensor frame |

### AI authority is a circuit breaker with hysteresis

```
 ACTIVE ──any fault──► QUARANTINE (250 ms, AI not even called: zero latency cost)
   ▲                         │ cool-down over
   │                         ▼
   └── 50 consecutive ── PROBATION (AI is called in *shadow*, PD keeps authority)
       on-time, in-envelope      │ any fault
       proposals                 └──────► QUARANTINE
```

A crash-looping or flaky model can never flap in and out of control. It has to earn
authority back with a clean record.

### Physical safety envelope (`src/common/rg_model.h`)

| Limit | Value | Action |
|---|---|---|
| Joint speed | 1.5 rad/s | direction-preserving scale-down |
| Joint acceleration | 25 rad/s² | rate limit when speeding up. Slowing down is **never** limited, so AI↔PD handovers are bumpless |
| Speed & separation (ISO/TS 15066 style) | 20 cm → 5 cm | linear slow-down, then a protective stop (auto-resume) |
| Measured joint torque | 12 N·m | collision → **latched** stop until an operator acknowledges it |
| E-stop circuit | open | workers bypassed, **latched** |
| Joint limits | ±2.6 / ±2.5 rad | motion *into* a limit is removed |
| Grip force | 40 N max, 15 N hold | clamp |
| Divergence | NaN/Inf or \|v\| > 4.5 rad/s | proposal **rejected** (failover), not clamped |

An **independent monitor** (`rg_env_verify`) re-checks every command the simulated drives
receive. The dashboard counter `UNSAFE CMDS APPLIED` has to stay at **0**.

## QNX 8.0 technologies used

| QNX feature | Where | Why it matters here |
|---|---|---|
| **Resource manager** (`resmgr_attach`, `iofunc_*`, `dispatch_*`, custom `devctl`) | `src/reflexgate_d/reflexgate_d.c` | One POSIX path (`/dev/reflexgate`, mode 0666) is the only route to the actuators. Clients don't need `sudo`. |
| **Synchronous message passing** `MsgSend`/`MsgReceive`/`MsgReply` | router ↔ workers | Each hop is one kernel copy of a fixed-size POD struct, with no queues or allocation |
| **`TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_SEND \| _NTO_TIMEOUT_REPLY)`** | `qnx_send()` | The **kernel** enforces the AI's deadline. A hung model can't hang the router. Worker channels are created **without** `_NTO_CHF_UNBLOCK` so the timeout works even after the worker has received the message (`rg_worker_chan.h`). |
| **Priority inheritance** | message passing + `PTHREAD_PRIO_INHERIT` mutex in `rg_sim_demo` | Workers run at the caller's priority. The 15 Hz renderer can't priority-invert the 500 Hz control thread. |
| **`SCHED_FIFO` + `mlockall`** | router 50, PD 35, AI 20, control thread 40-45 | Deterministic scheduling with no page faults on the hot path |
| **QPLMS** (Process Launch & Monitor Service, QNX 8.0's replacement for the deprecated HAM) | [`qplms/reflexgate.conf`](qplms/reflexgate.conf) | Declarative launch order (`depend`), `priority = "f:NN"`, `stype` security types, `repair = "RESTART"` for crashed workers. Launch-into-`stype` and restart-in-the-same-type are verified with secpol enforcing ([below](#qplms--immutable-secpol-kernel-enforced)). |
| **secpol** | [`secpol/reflexgate.secpol`](secpol/reflexgate.secpol) (+ [`reflexgate.system.secpol`](secpol/reflexgate.system.secpol), [`qplms_base.secpol`](secpol/qplms_base.secpol)) | The untrusted AI type (`rg_ai_t`) can't open the router, connect to the PD worker, register an actuator path, or give itself high-resolution timers, `mlockall` or a higher priority. Apps (`rg_client_t`) can only reach the router. Verified with the kernel enforcing an immutable policy ([below](#qplms--immutable-secpol-kernel-enforced)). |
| **slog2** | every process | Edge-triggered authority and safety audit: `slog2info -b reflexgate_d` |
| `name_attach`/`name_open`, `ChannelCreate(_NTO_CHF_DISCONNECT)`, `dispatch_create_channel` | workers | Lazy reconnect after QPLMS restarts a worker. `ENOENT` while it restarts counts as "dead". |

### Dashboard gallery

These are previews from the host build, using the in-process backend. The latency numbers
are from Linux, not QNX. On the target the same dashboard runs against `/dev/reflexgate`.

| | |
|---|---|
| ![nominal](docs/img/01_nominal_ai.png) Scene 1: the int8 policy has authority | ![safe stop](docs/img/05_safe_stop.png) Scene 5: AI diverging + PD hung → Tier-3 safe-stop |
| ![readmitted](docs/img/06_ai_readmitted.png) Scene 6: AI re-admitted after probation | ![hand](docs/img/07_hand_protective_stop.png) Scene 7: human hand → protective stop |
| ![estop](docs/img/09_estop_latched.png) Scene 9: E-stop, latched | ![crash](docs/img/03_ai_crash_pd.png) Scene 3: AI crashed, PD keeps tracking |

## Repository layout

```
01-reflexgate/
├── Makefile                     make (qcc QNX 8.0) · make host/test/qnxcheck/verify · make deploy
├── src/common/
│   ├── rg_protocol.h            wire contract, enums, devctl codes
│   ├── rg_model.h               2-DOF arm kinematics + safety-envelope constants
│   ├── rg_router.[ch]           3-tier pipeline + AI circuit breaker (portable, host-tested)
│   ├── rg_envelope.[ch]         interlocks, reject, shield, safe-stop, independent verifier
│   ├── rg_policy.[ch]           int8 MLP forward pass, PD controller, reference expert
│   ├── rg_mlp_weights.h         generated int8 weights + golden test vectors
│   ├── rg_plant.[ch]            simulated arm, figure-8 suturing path, hand, collision, E-stop
│   ├── rg_client.h              client API · rg_client_qnx.c (devctl) · rg_client_host.c (in-process)
│   ├── rg_worker_chan.h         timeout-safe worker channel (QNX)
│   └── rg_time.h rg_rt.h rg_log.h
├── src/reflexgate_d/            resource manager /dev/reflexgate
├── src/workers/                 rg_policy_ai · rg_policy_pd · shared worker loop + fault injection
├── src/tools/                   rg_sim_demo (dashboard) · rg_bench · rg_ctl
├── web/                         live browser dashboard: index.html · dashboard_server.py · rg_stream.c (see web/README.md)
├── tests/test_reflexgate.c      host unit + integration suite
├── tools/train_policy.py        behaviour cloning + int8 PTQ → rg_mlp_weights.h
├── tools/qnx-mock/              stand-in QNX headers + link stubs for `make qnxcheck`
├── qplms/reflexgate.conf        QPLMS configuration
├── secpol/reflexgate.secpol     security policy for the project types
├── secpol/reflexgate.system.secpol  glue: slogger2 access + what QPLMS may launch
├── secpol/qplms_base.secpol     plms_t type for QPLMS itself (shared with DriveVault; include once per image)
├── scripts/rg_start.sh rg_stop.sh   QPLMS launcher with a standalone-supervisor fallback
└── docs/img/ · docs/bench-logs/  (screenshots and saved measurements)
```

## Build

### On any Linux box (no QNX SDP): verify first

```sh
make verify        # = make host + make test + make qnxcheck
```

* `make host` builds `bin/host/{rg_sim_demo,rg_bench,rg_ctl,test_reflexgate}` with gcc. The host
  backend runs the **same router and policies** in-process, behind an emulated worker transport
  with QNX semantics: a timeout at exactly the budget, `ESRCH` on crash, and a restart after 600 ms.
* `make test` runs the 73-check suite: kinematics, MLP versus Python golden vectors, closed-loop
  tracking, every envelope rule, every router path, and a 500 Hz host closed loop with live faults.
* `make qnxcheck` compiles **every QNX translation unit** with `-D__QNX__ -O2 -Wall -Wextra -Werror`
  against stand-in headers that mirror the QNX 8.0 signatures. It does this with and without
  fault injection compiled in. It then **links** each QNX program from the exact source list
  the `qcc` rules use.

### For QNX 8.0 (WSL2 / Linux host with SDP 8.0)

Run the host commands below from the root of this checkout. Install QNX SDP 8.0 for Linux and
set `QNX_SDP_ENV` to the path of `qnxsdp-env.sh` if your SDK is installed somewhere other than `~/qnx800`.

```sh
source "${QNX_SDP_ENV:-$HOME/qnx800/qnxsdp-env.sh}"
make                      # qcc -Vgcc_ntox86_64 -Wall -Wextra  → bin/x86_64/*
make ARCH=aarch64le       # Raspberry Pi 4/5 (builds warning-free; not run on hardware yet)
make secpol               # secpolcompile reflexgate.secpol, plus the full
                          # qplms_base + reflexgate + reflexgate.system chain → bin/secpol/
```

## Run on the QNX 8.0 QEMU target

Start the x86_64 QNX 8.0 Quick Start image with guest SSH port 22 forwarded to `127.0.0.1:2223`.
From the unpacked image directory in a separate terminal:

```sh
qemu-system-x86_64 -cpu max -m 2048 -smp 2 -accel tcg,thread=multi -snapshot \
  -drive file=output/disk-qemu,format=raw,if=ide \
  -netdev user,id=net0,hostfwd=tcp:127.0.0.1:2223-:22 \
  -device virtio-net-pci,netdev=net0 -nographic
```

From the checkout with the SDP environment loaded, deploy and log in:

```sh
make deploy
ssh -p 2223 -c aes256-ctr -m hmac-sha2-256 -o ConnectTimeout=8 qnxuser@127.0.0.1
```

For a different VM, pass `TARGET_HOST`, `TARGET_PORT`, or `TARGET_USER` to `make deploy`.
Set `TARGET_SSH_OPTIONS` if the target needs different SSH options. The launch examples use
the default guest directory `/tmp/reflexgate`.

On the guest, start the router and try the client commands.

```sh
sudo sh /tmp/reflexgate/rg_start.sh            # QPLMS if plms is installed, else standalone
/tmp/reflexgate/rg_ctl probe 5                 # no sudo needed from here on
/tmp/reflexgate/rg_sim_demo                    # interactive dashboard (terminal ≥ 160x36; -C if narrower)
/tmp/reflexgate/rg_sim_demo -s                 # scripted 9-scene walkthrough (~84 s)
/tmp/reflexgate/rg_bench -n 20000              # RT: p50/p99/p99.9/max under full CPU load
/tmp/reflexgate/rg_bench -n 20000 -N           # naive scheduling, for comparison
/tmp/reflexgate/rg_bench -n 5000 -f hang       # benchmark the failover path itself
/tmp/reflexgate/rg_ctl stats ; /tmp/reflexgate/rg_ctl audit
slog2info -b reflexgate_d
sudo sh /tmp/reflexgate/rg_stop.sh
```

### Running under QPLMS

`plms` is not part of the QEMU Quick Start image. Without it, `rg_start.sh` falls back to a tiny
`sh` supervisor that restarts crashed workers. To use QPLMS proper, stage it from the SDP into
`/tmp/qplms/` on the target (the start/stop scripts look there; override with `QPLMS_DIR=`):

```sh
# Host, with the SDP environment loaded
ssh -p 2223 -c aes256-ctr -m hmac-sha2-256 -o ConnectTimeout=8 qnxuser@127.0.0.1 mkdir -p /tmp/qplms
scp -P 2223 -c aes256-ctr -o MACs=hmac-sha2-256 -o ConnectTimeout=8 \
    "$QNX_TARGET/x86_64/usr/sbin/plms" "$QNX_TARGET/x86_64/usr/sbin/plmsctrl" \
    "$QNX_TARGET/x86_64/usr/lib/libplms.so.1" qnxuser@127.0.0.1:/tmp/qplms/
```

On the guest:

```sh
sudo sh /tmp/reflexgate/rg_start.sh qplms        # plms -s reflexgate qplms/reflexgate.conf
export PATH=/tmp/qplms:$PATH LD_LIBRARY_PATH=/tmp/qplms
plmsctrl listall
sudo slay -s KILL rg_policy_ai; sleep 4; plmsctrl listall; pidin -f an_ | grep -E "rg_|reflex"
sudo sh /tmp/reflexgate/rg_stop.sh               # plmsctrl stop reflexgate, THEN plmsctrl shutdown
```

`rg_stop.sh` stops the QPLMS-managed components with `plmsctrl stop reflexgate` before it runs
`plmsctrl shutdown`, so QPLMS stops them on purpose instead of seeing exits it should repair. If
you stop by hand, use the same order.

On a secpol image, start plms in its own type: `PLMS_T=plms_t sh /tmp/reflexgate/rg_start.sh qplms`.
The shell you start it from needs a policy rule allowing the switch into `plms_t`.
[`secpol/qplms_base.secpol`](secpol/qplms_base.secpol) has a `console_t` example. QPLMS then
starts every component straight into the `stype` in `qplms/reflexgate.conf`.

## Live web dashboard

`web/` is a zero-dependency browser console for the same router: a single-file `index.html` (no npm, no CDN), a stdlib-only Python 3 server
(`dashboard_server.py`, Server-Sent Events) and `rg_stream.c`, a small C bridge built from this repo's own sources that prints one JSON line per
control-loop frame. Buttons inject the same faults as `rg_ctl` (AI hang, kill AI, divergence, hand, collision, E-stop). Full details: [`web/README.md`](web/README.md).

Host mode (Linux / WSL2 with gcc + make; emulated workers, so the timing is **not** real-time):

```bash
python3 web/dashboard_server.py          # builds web/ bridge, then open http://127.0.0.1:8080/
```

Follow the [dashboard setup guide](web/README.md#qnx-80-setup) to deploy `rg_stream`,
set up key-based SSH, and run the browser demo on QNX 8.0.

Honest status: the QNX path was exercised end-to-end against the QNX 8.0.0 Quick Start VM (`/dev/reflexgate` under the standalone supervisor):
live frames over SSH, AI hang to `PD_BACKUP`, kill-AI with supervisor respawn and readmission, E-stop latch, hand protective stop and the
bad-request rejections all behaved as in the terminal demo. The browser rendering itself was checked in headless Chrome on the host, not against the VM.


## Fault-injection walkthrough

From the dashboard keys, `rg_ctl fault …`, worker CLI flags (`-j/-p/-H/-N/-D`), or signals
(`SIGUSR1` toggles jitter, `SIGUSR2` toggles divergence):

| Key | `rg_ctl` | Injected fault | What you'll see |
|---|---|---|---|
| `a` | `fault ai jitter 3000 30` | 3 ms spikes on 30% of inferences | `ai_timeout`, then PD in the same cycle, then QUARANTINE → PROBATION → AI |
| `h` | `fault ai hang` | AI stalls 500 ms every request | PD serves. Quarantine means no timeout cost per cycle. |
| `c` | `fault ai crash` | AI worker `SIGKILL`s itself | `ai_dead` (`ESRCH`). QPLMS/supervisor restarts it, then probation. |
| `n` / `d` | `fault ai nan` / `diverge` | NaN / 25 rad/s outputs | `ai_envelope`: **rejected**, PD serves |
| `p` / `k` | `fault pd hang` / `crash` | backup fails too (combine with an AI fault) | Red `SAFE_STOP`, `BOTH_TIERS_FAIL (0x20)` |
| `o` | – | a hand reaches toward the tool tip | `SLOW xx%`, then `PROTECTIVE STOP (0x11)`, auto-resume when it leaves |
| `t` | – | 18 N·m collision torque | `TORQUE_LIMIT (0x12)`, then `LATCHED` until `r` / `rg_ctl ack` |
| `e` | – | E-stop circuit open | `ESTOP (0x10)`, workers bypassed, latched |
| `x`/`r`/`z` | `fault ai none` / `ack` / `reset` | clear / acknowledge / zero stats | |

Start `reflexgate_d -F` (production lock) and every fault-injection request is refused
with `EPERM`. Compile with `-DRG_NO_FAULT_INJECTION` and the code is removed entirely.

## Measured on QNX 8.0

The measurements below come from the saved runs in [`docs/bench-logs/`](docs/bench-logs/).
Local hostnames and checkout paths in the public transcripts are redacted.
Unless noted otherwise, the target is QNX 8.0.0 x86_64 in QEMU **with KVM (2 vCPU)** under WSL2
on a Windows desktop, with the default 1 ms system tick. This is a virtual machine, not bare metal
or a production board. `rg_bench` drives a 1 kHz loop (1000 µs period and deadline) against the
real `/dev/reflexgate`, with 2 CPU-load threads, and the stack runs under QPLMS. The bench client's
own `mlockall` was refused in these runs ("mlockall refused (continuing)").

* **Router service** is the time spent inside `reflexgate_d` for one request.
* **devctl RTT** is the client-side round trip.
* **release → response** is measured from the cycle's scheduled release time. It therefore also
  includes the bench thread's own wake-up delay in the guest.

### Nominal: 5 runs × 5,000 requests ([`qnx_5runs.txt`](docs/bench-logs/qnx_5runs.txt))

Each cell gives the min / median / max across the 5 runs.

| µs | p50 | p99 | max |
|---|---|---|---|
| Router service | 7 / 7 / 8 | 15 / 16 / 22 | 47 / 225 / 294 |
| devctl RTT | 13 / 13 / 14 | 27 / 31 / 41 | 122 / 285 / 309 |
| release → response | 179 / 277 / 659 | 229 / 478 / 922 | 532 / 819 / 3354 |

* **Router deadline misses:** 0 of 25,000.
* **release → response misses:** 3 of 25,000 (0.012 %).
* **IPC errors:** 0.
* **AI authority:** 100 % in every run.

These 5 runs used the build *before* the high-resolution-timeout change below. Three nominal runs
with the current default build are in [`qnx_hang_upgraded.txt`](docs/bench-logs/qnx_hang_upgraded.txt):

* **Router service:** p50 8 µs, p99 14–27 µs, max 50–287 µs.
* **Router deadline misses:** 0.
* **release → response misses:** 0, 0 and 6 out of 5,000.

### AI hang: high-resolution worker timeouts + 250 µs re-probe cap ([`qnx_hang_upgraded.txt`](docs/bench-logs/qnx_hang_upgraded.txt))

**Problem.** On QNX 8.0 a `TimerTimeout` normally expires on a system tick (1 ms here). The tick
can't be changed at runtime on this image: `ClockPeriod()` returns "Not supported" and the tick
stays at 1,000,000 ns. When a quarantined AI that is still hung is re-probed, its timeout can expire
up to a tick late. That uses up the whole 1 ms cycle, leaves no time for the PD backup, and forces
a SAFE_STOP. The earlier build showed this in [`qnx_hang_run.txt`](docs/bench-logs/qnx_hang_run.txt):
7 router deadline misses, a 1002 µs max and 20 SAFE_STOPs in 5,000 cycles.

**Fix (now the default).** Before each worker `MsgSend`, `reflexgate_d` sets `TIMER_TOLERANCE` to
1 ns, which gives a high-resolution timer (`-H 1`). It also caps the AI's timeout during a re-probe
at 250 µs (`-p 250`).

`rg_bench -n 5000 -f hang`, one run per configuration:

| Configuration | Router deadline misses | Router max (µs) | PD / SAFE_STOP |
|---|---|---|---|
| A: `-H 0 -p 0` (old behaviour) | 10 | 1022 | 99.60 % / 0.40 % |
| B: `-H 0 -p 250` (cap only) | 9 | 1025 | 99.60 % / 0.40 % |
| C: `-H 1 -p 0` (high-res only) | 0 | 646 | 100 % / 0 % |
| **D: `-H 1 -p 250` (default)** | **0** | **378** | **100 % / 0 %** |

The high-resolution timeout is the actual fix: the cap on its own (B) doesn't help. The cap then
lowers the worst case further.

Three more runs of D gave router max 389, 380 and 327 µs, with 0 router misses and 0 SAFE_STOPs in
every run. One of those runs had a single release → response miss: one 134,981 µs outlier on the
client side. Its cause was not identified.

### December 3 KVM recheck

The [recheck transcript](docs/bench-logs/qnx_kvm_recheck_2026-12-03.txt) records two workloads on
QNX 8.0.0 in QEMU/KVM with two vCPUs and screen capture off:

| Workload | Router deadline misses | Slowest router service | Scheduled release → response |
|---|---:|---:|---|
| Default 1 kHz benchmark, 15,000 nominal cycles and 20,000 AI-hang cycles | 0 / 35,000 | 600 µs | 10 misses, 1,243 µs max |
| Full nine-scene simulated fault demo, 41,926 cycles at 500 Hz | 195 / 41,926 | 22,730 µs | — |

Both workloads used a 1,000 µs router deadline. The nine-scene demo reports client IPC round-trip
time and recorded zero unsafe simulated commands and zero IPC errors. Its `SAFE` verdict allows
deadline misses. A hard end-to-end deadline would require target-hardware evidence and worst-case
timing analysis for the intended workload and faults.

### QPLMS + immutable secpol, kernel-enforced

Logs: [`qplms_secpol_combined.txt`](docs/bench-logs/qplms_secpol_combined.txt) and
[`secpol_live_enforcement.txt`](docs/bench-logs/secpol_live_enforcement.txt).

The Quick Start image boots with **no** security policy (`secpol -Q` → `policy id:0`, see
[`secpol_check.txt`](docs/bench-logs/secpol_check.txt)). Enforcement was therefore tested on a
separate throw-away image built with `mkqnximage --secpol=secure --policy=…`.

The policy has two parts:

* Rules learned by `secpolgenerate` for the stock system services only.
* The hand-written project files, unchanged: `qplms_base` + `reflexgate` + `reflexgate.system`
  (+ DriveVault's files).

`secpol -Q` reported the policy as **immutable**.

The project's own start script launched the stack: `PLMS_T=plms_t sh rg_start.sh qplms`.

* **Types at launch.** QPLMS started every component straight into its `stype`, per `pidin -f an_`:
  * `rg_policy_pd` → `rg_pd_t`
  * `rg_policy_ai` → `rg_ai_t`
  * `reflexgate_d` → `reflexgate_t`
  * `plms` itself → `plms_t__run`
* **Crash and restart.** `SIGKILL` of `rg_policy_ai`, then `rg_policy_pd`, then `reflexgate_d`:
  QPLMS restarted each one with a new PID, and **in the same type**.
* **Denied by the kernel while the QPLMS-launched stack was live.**
  * `rg_ai_t`:
    * open `/dev/reflexgate`, `name_open reflexgate_pd`, attach `/dev/actuator`,
      `TIMER_TOLERANCE`, `mlockall` and `SCHED_FIFO 100` → EPERM
    * `name_attach` of an undeclared name → EACCES
  * `rg_client_t`: `name_open` of the workers → EPERM.
  * `rg_pd_t`: open `/dev/reflexgate` and `TIMER_TOLERANCE` → EPERM.
* **Allowed (positive controls).**
  * `reflexgate_t`: high-resolution timers and `mlockall`.
  * `rg_client_t`: open `/dev/reflexgate`.
* **Negative `stype` control.** A component that asked QPLMS for a type plms may not assign was
  refused: "error during spawning process … Operation not permitted".
* **Bench under enforcement.**
  * `rg_bench -n 2000`: 0 router deadline misses, AI 100 %.
  * After all three restarts, `rg_bench -n 1000`: 2 router misses (1079 and 1108 µs).
* **Shutdown.** `rg_stop.sh` (`plmsctrl stop`, then `shutdown`) left nothing running.

Caveats:

* **No KVM for the enforcement VM.** It ran on QEMU TCG (software CPU emulation), so its timings
  are slower and noisier. Don't compare them with the KVM numbers above.
* **The original starter policy failed the first enforcement test** (run 0 in
  `secpol_live_enforcement.txt`). It couldn't even start the processes, so the rules were corrected. The shipped `.secpol` files are the corrected ones.
* **The learned base is image-specific.** It was not published as part of the project policy.
  Regenerate it for your own image.

### `make host` is a software harness, not an IPC benchmark

`make host` runs the same router and policy code inside **one Linux process**, with an emulated
worker transport. It shows the logic is correct: 73 checks, fault paths and envelope rules. It
doesn't measure QNX message passing or real-time behaviour. Its numbers
([`linux_5runs.txt`](docs/bench-logs/linux_5runs.txt)) can't be compared with the QNX numbers above.

## Verification status

| Check | Result |
|---|---|
| `make test` (host, gcc 14) | **73/73 passed**: int8 C forward pass matches Python bit-exactly (max err 0.000000). AI vs. expert RMSE 0.108 rad/s. Mean tracking error on the 10 s figure-8: AI 13.2 mm, PD 16.5 mm. 0 envelope violations. |
| Host 500 Hz closed loop with live faults (in the suite) | nominal → AI hang → AI crash → AI diverge + PD hang → recovery: right tier in every phase, **0 unsafe commands** |
| `rg_sim_demo -H -s` (scripted, host, in-process) | 41,978 cycles, **0 unsafe commands, 0 IPC errors**. Linux isn't an RTOS: the latest WSL2 run had 32 deadline misses, and the count varies from run to run. |
| `make qnxcheck` | all 12 QNX TUs `-Werror` clean (with and without fault injection), all 6 QNX programs link |
| `qcc` on SDP 8.0 (gcc 12.2.0, `-Wall -Wextra`) | `make clean && source ~/qnx800/qnxsdp-env.sh && make && make secpol && make host && make verify` on a clean copy of the git-tracked files: **0 errors, 0 warnings**, 6 x86_64 programs. `make ARCH=aarch64le` is also warning-free. |
| `make secpol` | `secpolcompile` OK for `reflexgate.secpol` and for the full `qplms_base` + `reflexgate` + `reflexgate.system` chain |
| On the QNX 8.0 target | See [Measured on QNX 8.0](#measured-on-qnx-80) |

## Devpost judging highlights

* **Technical implementation.** Real QNX primitives do the safety-critical work. The kernel
  enforces the AI deadline, the resmgr is the only path to the actuators, QPLMS handles
  restarts, secpol isolates the model, and priority inheritance runs end to end. A real
  quantized NN forward pass runs in C. 73 automated checks pass.
* **Design.** It's a complete product experience: a one-command start and a live operating-room
  dashboard (authority badge, latency percentiles, tier mix, envelope clamps, human distance,
  audit log, arm canvas). A scripted 9-scene demo is ready to record, and `rg_bench` produces
  the numbers.
* **Potential impact.** It's a drop-in safety pattern for any learned policy on a robot. It's
  aligned with ISO 10218 / ISO/TS 15066 concepts (protective stop, speed & separation, power &
  force limiting, latched E-stop), and every decision carries an auditable fault code for
  certification evidence.
* **Innovation & AI creativity.** The AI isn't removed, it's *contained*. The circuit breaker
  with probation-based re-admission lets a model earn authority back. Bumpless AI↔PD handover
  comes from the acceleration-limited shield. The model's output gets rejected rather than
  clamped when it's clearly broken.
* **Best use of QNX-specific tech.** Resmgr, `MsgSend` + `TimerTimeout`, a no-`_NTO_CHF_UNBLOCK`
  worker channel, QPLMS, secpol, slog2, `SCHED_FIFO`, priority inheritance.

## Honest limitations / roadmap

* **The arm and hand are simulated** client-side (`rg_plant.c`). On a real cell they'd be replaced
  by drive/EtherCAT I/O, and `rg_sim_demo`'s control thread would become the cell controller.
* **QNX measurements here come from desktop QEMU guests.** The controlled benchmarks used KVM.
  The live dashboard video and the security-policy demonstrations used TCG software emulation.
  The aarch64 target was build-verified.
* **The deadline results depend on the measurement and configuration.** The six KVM benchmark
  repeats with the current defaults had zero router-service misses, as recorded in
  [`qnx_hang_upgraded.txt`](docs/bench-logs/qnx_hang_upgraded.txt). The earlier AI-hang
  configurations and the software-emulated demo recorded router-service misses. Scheduled
  release → response also includes client wake-up delay. The logs report 3 misses in the earlier
  25,000-request set, 6 in one later 5,000-request nominal run, and a 134,981 µs outlier in one hang run.
  The [December 3 KVM recheck](#december-3-kvm-recheck) also recorded router-service misses in the
  full scripted fault demo.
* **The secpol policy is verified, but the image setup is manual.** The project rules are
  hand-written and verified under enforcement. The rules for stock system services come from
  `secpolgenerate` on your own image, and you build the secure image with `mkqnximage`.
* **QPLMS heartbeat monitoring isn't implemented yet.** It is the planned next step
  (`task "monitor"` + `fsp_plms_WatchdogHeartbeat()`). Crash restart through
  `repair = "RESTART"` works today.
* **`rg_ctl` in the host build** talks to its own in-process router, and every run starts fresh.
  It's meaningful against the real `/dev/reflexgate` on QNX.

## License

MIT. See [LICENSE](LICENSE).
