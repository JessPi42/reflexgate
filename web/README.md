# ReflexGate live web dashboard

A zero-dependency browser console for ReflexGate: watch the 500 Hz control loop, the three-tier
authority hand-over, the AI circuit breaker and the router's microsecond service times **live**,
and break things with one click (AI hang, SIGKILL the AI, divergence, E-stop, human hand, collision…).

* `index.html` - one self-contained file (inline CSS, vanilla JS, SVG/canvas). No npm, no CDN, no fonts.
* `dashboard_server.py` - stdlib-only Python 3.7+ HTTP + Server-Sent-Events bridge.
* `rg_stream.c` + `Makefile` - a ~400 line C bridge that runs the same closed loop as `rg_sim_demo`
  against the **unmodified** ReflexGate client API and prints one JSON line per frame. It is built
  from the repo's own sources (`../src/common/*`), so the dashboard shows exactly what the router decided.

```
browser --SSE /api/stream, POST /api/action--> dashboard_server.py --stdin/stdout NDJSON--> rg_stream
                                                                                              |
                          QNX 8.0:  devctl() --> /dev/reflexgate (reflexgate_d + rg_policy_ai/pd under QPLMS)
                          host:     in-process router + emulated workers (same router core)
```

## Run it

Run the commands from the root of this checkout.

| Where | Command (from the repo root) |
|---|---|
| **Host demo** (Linux / WSL2 with gcc+make; builds `rg_stream` automatically) | `python3 web/dashboard_server.py` |
| **Live QNX 8.0 VM over SSH** | `python3 web/dashboard_server.py --mode qnx --ssh qnxuser@127.0.0.1` |
| **Running on the QNX target itself** (needs python3 there) | `python3 web/dashboard_server.py --mode qnx` |

Open **http://127.0.0.1:8080/**. Ctrl-C stops the dashboard server and bridge. The guest stack has its own stop command below.

### QNX 8.0 setup

Start the [Quick Start VM](../README.md#run-on-the-qnx-80-qemu-target). To use QPLMS, follow
[the SDK staging steps](../README.md#running-under-qplms).

On the host, load the SDK, build and deploy the stack and stream bridge, and authorize your SSH key.

```sh
source "${QNX_SDP_ENV:-$HOME/qnx800/qnxsdp-env.sh}"
make deploy
make -C web deploy
ssh-copy-id -p 2223 -o Ciphers=aes256-ctr -o MACs=hmac-sha2-256 qnxuser@127.0.0.1
ssh -p 2223 -c aes256-ctr -m hmac-sha2-256 -o ConnectTimeout=8 qnxuser@127.0.0.1
```

The SSH session is on the guest. Start the stack there. The launcher uses QPLMS if staged and its standalone supervisor otherwise.

```sh
sudo sh /tmp/reflexgate/rg_start.sh
```

From the checkout in a separate host terminal, run `python3 web/dashboard_server.py --mode qnx --ssh qnxuser@127.0.0.1`.
When finished, stop the dashboard with Ctrl-C and run `sudo sh /tmp/reflexgate/rg_stop.sh` on the guest.

The dashboard uses key-based SSH (`BatchMode=yes`) and defaults to port `2223`, cipher `aes256-ctr`,
and MAC `hmac-sha2-256`. For a different guest, pass the same `TARGET_HOST`, `TARGET_PORT`, `TARGET_USER`, and
`TARGET_SSH_OPTIONS` overrides to both deployment commands as needed. Match them on the dashboard command
with `--ssh`, `--ssh-port`, and repeatable `--ssh-opt` options.

On Windows: run the server with Windows Python and `--mode qnx --ssh ...` (uses the built-in OpenSSH
`ssh.exe`), and build `rg_stream` inside WSL2 as above. Host mode needs gcc/make, so run it in WSL2.

### Server options

`--port 8080` `--bind 127.0.0.1` `--ssh-bin ssh` `--remote-dir /tmp/reflexgate`
`--arch x86_64` `--bin PATH` `--no-build` `--stream-args "-p 2000 -d 1000"` `--verbose`
(`rg_stream` flags: `-p period_us` loop period, `-d deadline_us`, `-P prio`, `-f fps`).

Keep the demo on loopback. The fault controls accept local requests without authentication.

## What you see

* **Arm visualizer** - live θ1/θ2, tool trail, target waypoint on the suturing figure-8, a human hand with the
  200 mm slow zone and 50 mm protective-stop ring, E-STOP / collision overlays, torque / velocity / grip meters.
  The arm is coloured by whichever tier is in command.
* **Authority banner** - `AI_PRIMARY` (green) / `PD_BACKUP` (amber) / `SAFE_STOP` (red), the router's reason code,
  the safety fault, latch state and a 15 s authority timeline.
* **AI circuit breaker** - ACTIVE → QUARANTINE → PROBATION with the `0/50 → 50/50` shadow-cycle progress bar and readmission.
* **Latency chart** - router service time per cycle (log or linear), the 1,000 µs service deadline line, and submission-to-reply `devctl` round-trip time. The chart shows router service p50, p99 and max, plus `devctl` RTT p99.
* **Scoreboard** - `UNSAFE COMMANDS APPLIED` (independent plant-side envelope check), deadline misses, IPC errors, AI deaths,
  envelope vetoes, readmissions, safe-stop cycles.
* **Audit trail** - the router's edge-triggered authority log.
* **Guided demo** - ▶ button runs the same 9-scene, ~80 s storyline as `rg_sim_demo -s`, with on-screen captions - made for the <3 min video.

Keyboard (same as the terminal demo): `H` hang · `C` kill AI · `D` diverge · `N` NaN · `A` jitter · `P` hang PD · `K` kill PD ·
`O` hand · `T` collision · `E` e-stop · `R` ack · `X` clear · `Z` reset stats.

## API

| | |
|---|---|
| `GET /` | the dashboard |
| `GET /api/state` | latest frame + info + recent events (JSON) |
| `GET /api/stream` | SSE: `hello`, `status`, `frame` (~20 Hz), `event` messages |
| `GET /api/info` | mode, backend, connection state |
| `POST /api/action` | `{"action":"fault","target":"ai","mode":"hang"}` · modes `none jitter hang crash nan diverge`; also `hand`, `estop` (`value` `0/1/toggle`), `collision`, `ack`, `clear`, `reset` |

Responses: `200 {"ok":true}`, `400` bad action, `403` cross-origin, `409` the router refused, `415` wrong content type,
`503` no target connected. The action list is a whitelist - the server never forwards free text to the target.

## Notes / honesty

* Host mode runs the **emulated** worker transport (the router, policies and shield are the real code; IPC and process
  death are emulated, "Kill AI" = the router's one-shot crash fault + an emulated 600 ms supervisor restart).
  Host timing is **not** real-time: on a busy desktop you can see deadline misses and overruns that QNX does not have.
  Quote latency numbers only from `--mode qnx` runs.
* On QNX, "Kill AI/PD Process" uses the router's crash fault, which makes the real worker `SIGKILL` itself; QPLMS then respawns it.
* Fault injection must be compiled in (the default; not `-DRG_NO_FAULT_INJECTION`).
* The server binds to 127.0.0.1 by default and refuses cross-origin POSTs (the page can inject faults - don't expose it to an untrusted network).
