#!/usr/bin/env python3
"""
ReflexGate live dashboard server  (Python 3.7+, standard library only).

Serves web/index.html and bridges the browser to the real system:

    browser <-- SSE /api/stream, POST /api/action --> dashboard_server.py
                                                          |  stdin/stdout (NDJSON)
                                                          v
                                                      rg_stream  --devctl--> /dev/reflexgate (QNX 8.0)
                                                              or  --in-process router-->  (host build)

Run (from the repo root):
    python3 web/dashboard_server.py                       # host demo: builds + runs the host engine
    python3 web/dashboard_server.py --mode qnx --ssh qnxuser@127.0.0.1
                                                          # live QNX 8.0 VM (rg_stream deployed to /tmp/reflexgate)
    python3 web/dashboard_server.py --mode qnx            # run ON a QNX target (local ./bin/<arch>/rg_stream)
Then open http://127.0.0.1:8080/

Endpoints:
    GET  /                 the dashboard (single-file index.html)
    GET  /api/state        latest frame + info as JSON
    GET  /api/stream       Server-Sent Events: hello / frame / event / status messages
    GET  /api/info         mode, backend, connection state
    POST /api/action       {"action": "...", ...}  fault injection / scene control
"""
import argparse
import http.server
import json
import os
import platform
import queue
import shlex
import signal
import socketserver
import subprocess
import sys
import threading
import time
import urllib.parse

sys.dont_write_bytecode = True      # keep web/ free of __pycache__

# ----------------------------------------------------------------------------- product config
PRODUCT = "ReflexGate"
STREAM_BIN = "rg_stream"
DEFAULT_REMOTE_DIR = "/tmp/reflexgate"
DEFAULT_PORT = 8080

FAULT_TARGETS = ("ai", "pd")
FAULT_MODES = ("none", "jitter", "hang", "crash", "nan", "diverge")


def build_command(a):
    """Map a JSON action to ONE whitelisted stream command line. Returns (cmd, name) or raises ValueError."""
    act = a.get("action")
    if act == "fault":
        tgt, mode = a.get("target"), a.get("mode")
        if tgt not in FAULT_TARGETS or mode not in FAULT_MODES:
            raise ValueError("fault needs target ai|pd and mode " + "|".join(FAULT_MODES))
        parts = ["fault", tgt, mode]
        if mode in ("hang", "jitter"):
            for key, hi in (("param_us", 5000000), ("pct", 100)):
                if key in a and a[key] is not None:
                    v = int(a[key])
                    if not 0 <= v <= hi:
                        raise ValueError(key + " out of range")
                    parts.append(str(v))
                elif key == "param_us" and "pct" in a:
                    parts.append("0")
        return " ".join(parts), "fault"
    if act in ("hand", "estop"):
        v = str(a.get("value", "toggle"))
        if v not in ("0", "1", "toggle"):
            raise ValueError("value must be 0|1|toggle")
        return "%s %s" % (act, v), act
    if act in ("collision", "ack", "clear", "reset"):
        return act, act
    raise ValueError("unknown action %r" % (act,))


# ----------------------------------------------------------------------------- bridge
class Bridge:
    """Owns the stream subprocess, fans its NDJSON out to SSE clients, relays commands."""

    def __init__(self, argv_factory, label):
        self.argv_factory = argv_factory
        self.label = label
        self.lock = threading.Lock()
        self.clients = set()
        self.latest = None
        self.hello = None
        self.events = []             # last N events
        self.status = {"type": "status", "connected": False, "error": "starting"}
        self.proc = None
        self.stop = threading.Event()
        self.replies = queue.Queue()
        self.cmd_lock = threading.Lock()
        self.stderr_tail = []
        self.started = time.time()
        self.frames = 0
        self.thread = threading.Thread(target=self._run, daemon=True)

    # -- pub/sub
    def subscribe(self):
        q = queue.Queue(maxsize=200)
        with self.lock:
            self.clients.add(q)
            first = []
            if self.hello:
                first.append(self.hello)
            first.append(self.status)
            first.extend(self.events[-60:])
            if self.latest:
                first.append(self.latest)
        for m in first:
            q.put_nowait(m)
        return q

    def unsubscribe(self, q):
        with self.lock:
            self.clients.discard(q)

    def publish(self, msg):
        with self.lock:
            for q in list(self.clients):
                try:
                    q.put_nowait(msg)
                except queue.Full:                  # slow browser: drop its oldest, keep it live
                    try:
                        q.get_nowait()
                        q.put_nowait(msg)
                    except (queue.Empty, queue.Full):
                        pass

    def set_status(self, connected, error=""):
        self.status = {"type": "status", "connected": connected, "error": error}
        self.publish(self.status)

    # -- subprocess lifecycle
    def start(self):
        self.thread.start()

    def _drain_stderr(self, proc):
        for line in proc.stderr:
            line = line.rstrip()
            if line:
                self.stderr_tail = (self.stderr_tail + [line])[-5:]
                sys.stderr.write("[%s] %s\n" % (STREAM_BIN, line))

    def _run(self):
        backoff = 1.0
        while not self.stop.is_set():
            try:
                argv = self.argv_factory()
                sys.stderr.write("dashboard: starting %s\n" % " ".join(shlex.quote(x) for x in argv))
                self.proc = subprocess.Popen(argv, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                             stderr=subprocess.PIPE, universal_newlines=True, bufsize=1)
            except Exception as e:                  # noqa: BLE001
                self.set_status(False, "cannot start %s: %s" % (STREAM_BIN, e))
                if self.stop.wait(backoff):
                    break
                backoff = min(backoff * 2, 5.0)
                continue
            threading.Thread(target=self._drain_stderr, args=(self.proc,), daemon=True).start()
            got_any = False
            for line in self.proc.stdout:
                line = line.strip()
                if not line:
                    continue
                try:
                    msg = json.loads(line)
                except ValueError:
                    continue
                t = msg.get("type")
                if t == "reply":
                    self.replies.put(msg)
                    continue
                if not got_any:
                    got_any = True
                    backoff = 1.0
                    self.set_status(True, "")
                if t == "hello":
                    self.hello = msg
                elif t == "frame":
                    self.latest = msg
                    self.frames += 1
                elif t == "event":
                    self.events.append(msg)
                    del self.events[:-200]
                elif t == "fatal":
                    self.stderr_tail.append(msg.get("error", "fatal"))
                self.publish(msg)
            rc = self.proc.wait()
            if self.stop.is_set():
                break
            err = (self.stderr_tail[-1] if self.stderr_tail else "") or "stream exited (rc=%s)" % rc
            self.latest = None
            self.set_status(False, "%s - retrying" % err)
            if self.stop.wait(backoff):
                break
            backoff = min(backoff * 2, 5.0)

    def shutdown(self):
        self.stop.set()
        p = self.proc
        if p and p.poll() is None:
            try:
                p.stdin.write("quit\n")
                p.stdin.flush()
                p.stdin.close()
            except Exception:                        # noqa: BLE001
                pass
            try:
                p.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                p.terminate()
                try:
                    p.wait(timeout=2.0)
                except subprocess.TimeoutExpired:
                    p.kill()

    # -- commands
    def command(self, line, name, timeout=2.0):
        p = self.proc
        if not (self.status.get("connected") and p and p.poll() is None):
            return 503, {"ok": False, "error": "not connected to %s: %s" % (self.label, self.status.get("error", ""))}
        with self.cmd_lock:
            while True:
                try:
                    self.replies.get_nowait()        # discard stale replies
                except queue.Empty:
                    break
            try:
                p.stdin.write(line + "\n")
                p.stdin.flush()
            except Exception as e:                   # noqa: BLE001
                return 503, {"ok": False, "error": "write failed: %s" % e}
            deadline = time.time() + timeout
            while time.time() < deadline:
                try:
                    r = self.replies.get(timeout=max(0.05, deadline - time.time()))
                except queue.Empty:
                    break
                if r.get("cmd") == name:
                    return (200 if r.get("ok") else 409), {"ok": bool(r.get("ok")), "cmd": line, "msg": r.get("msg", "")}
            return 504, {"ok": False, "error": "no reply to %r" % line}


# ----------------------------------------------------------------------------- HTTP
class Handler(http.server.BaseHTTPRequestHandler):
    server_version = PRODUCT + "Dashboard/1.0"
    protocol_version = "HTTP/1.1"
    bridge = None        # set in main()
    info = {}
    html_path = ""

    def log_message(self, fmt, *args):
        if self.server.verbose:
            sys.stderr.write("%s - %s\n" % (self.address_string(), fmt % args))

    def _send(self, code, body, ctype="application/json", extra=None):
        if isinstance(body, (dict, list)):
            body = json.dumps(body, separators=(",", ":"))
        if isinstance(body, str):
            body = body.encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        for k, v in (extra or {}).items():
            self.send_header(k, v)
        self.end_headers()
        self.wfile.write(body)

    def _info(self):
        b = self.bridge
        d = dict(self.info)
        d.update({"connected": b.status.get("connected", False), "error": b.status.get("error", ""),
                  "backend": (b.hello or {}).get("backend", ""), "frames": b.frames,
                  "uptime_s": round(time.time() - b.started, 1)})
        return d

    def do_GET(self):
        path = urllib.parse.urlparse(self.path).path
        if path in ("/", "/index.html"):
            try:
                with open(self.html_path, "rb") as f:
                    self._send(200, f.read(), "text/html; charset=utf-8")
            except OSError as e:
                self._send(500, "cannot read index.html: %s" % e, "text/plain")
        elif path == "/api/state":
            self._send(200, {"info": self._info(), "frame": self.bridge.latest,
                             "events": self.bridge.events[-60:]})
        elif path == "/api/info":
            self._send(200, self._info())
        elif path == "/healthz":
            self._send(200, "ok\n", "text/plain")
        elif path == "/api/stream":
            self._sse()
        else:
            self._send(404, {"error": "not found"})

    def _sse(self):
        q = self.bridge.subscribe()
        try:
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Connection", "keep-alive")
            self.send_header("X-Accel-Buffering", "no")
            self.end_headers()
            self.wfile.write(b"retry: 1000\n\n")
            self.wfile.flush()
            while not self.server.stopping.is_set():
                try:
                    m = q.get(timeout=10)
                    self.wfile.write(b"data: " + json.dumps(m, separators=(",", ":")).encode() + b"\n\n")
                except queue.Empty:
                    self.wfile.write(b": keep-alive\n\n")
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass
        finally:
            self.bridge.unsubscribe(q)
            self.close_connection = True

    def do_POST(self):
        path = urllib.parse.urlparse(self.path).path
        if path != "/api/action":
            return self._send(404, {"error": "not found"})
        # CSRF guard: this endpoint injects faults, so only same-origin pages may call it.
        origin = self.headers.get("Origin")
        if origin and urllib.parse.urlparse(origin).netloc != self.headers.get("Host", ""):
            return self._send(403, {"ok": False, "error": "cross-origin request refused"})
        if "application/json" not in (self.headers.get("Content-Type") or ""):
            return self._send(415, {"ok": False, "error": "Content-Type must be application/json"})
        try:
            n = int(self.headers.get("Content-Length") or 0)
            if not 0 < n <= 4096:
                raise ValueError("bad length")
            body = json.loads(self.rfile.read(n).decode("utf-8"))
            if not isinstance(body, dict):
                raise ValueError("body must be an object")
            line, name = build_command(body)
        except (ValueError, TypeError) as e:
            return self._send(400, {"ok": False, "error": str(e)})
        code, res = self.bridge.command(line, name)
        self._send(code, res)


class Server(socketserver.ThreadingMixIn, http.server.HTTPServer):
    daemon_threads = True
    allow_reuse_address = True
    verbose = False

    def __init__(self, *a, **kw):
        self.stopping = threading.Event()
        super().__init__(*a, **kw)


# ----------------------------------------------------------------------------- main
def main():
    here = os.path.dirname(os.path.abspath(__file__))
    root = os.path.dirname(here)
    ap = argparse.ArgumentParser(description=PRODUCT + " live web dashboard (stdlib only)")
    ap.add_argument("--mode", choices=("host", "qnx"), default="host",
                    help="host: local host-emulation build (default). qnx: real QNX 8.0 /dev/ nodes "
                         "(over --ssh, or local when run on the QNX target)")
    ap.add_argument("--port", type=int, default=DEFAULT_PORT)
    ap.add_argument("--bind", default="127.0.0.1", help="local demo bind address (default 127.0.0.1)")
    ap.add_argument("--ssh", default="", metavar="USER@HOST", help="qnx mode: run the stream binary on this QNX target")
    ap.add_argument("--ssh-port", type=int, default=2223, help="QNX SSH port (default 2223)")
    ap.add_argument("--ssh-bin", default="ssh")
    ap.add_argument("--ssh-opt", action="append", default=[], metavar="OPT",
                    help="extra ssh -o option, repeatable (e.g. IdentityFile=PATH)")
    ap.add_argument("--remote-dir", default=DEFAULT_REMOTE_DIR, help="qnx+ssh: directory holding " + STREAM_BIN)
    ap.add_argument("--arch", default="x86_64", help="qnx local: bin/<arch>/" + STREAM_BIN)
    ap.add_argument("--bin", default="", help="override path of the local " + STREAM_BIN + " binary")
    ap.add_argument("--no-build", action="store_true", help="host mode: never run make")
    ap.add_argument("--stream-args", default="", help="extra args for " + STREAM_BIN)
    ap.add_argument("--verbose", action="store_true")
    args = ap.parse_args()

    extra = shlex.split(args.stream_args)

    def local_bin():
        if args.bin:
            return args.bin
        if args.mode == "host":
            return os.path.join(root, "bin", "host", STREAM_BIN)
        return os.path.join(root, "bin", args.arch, STREAM_BIN)

    def argv_factory():
        if args.mode == "qnx" and args.ssh:
            remote = "cd %s && LD_LIBRARY_PATH=. exec ./%s %s" % (shlex.quote(args.remote_dir), STREAM_BIN,
                                                                  " ".join(shlex.quote(x) for x in extra))
            argv = [args.ssh_bin, "-p", str(args.ssh_port), "-o", "BatchMode=yes", "-o", "ConnectTimeout=5",
                    "-o", "ServerAliveInterval=5", "-o", "ServerAliveCountMax=2"]
            for o in args.ssh_opt:
                argv += ["-o", o]
            argv += ["-o", "Ciphers=aes256-ctr", "-o", "MACs=hmac-sha2-256"]
            return argv + [args.ssh, remote]
        b = local_bin()
        if not os.path.exists(b) and args.mode == "host" and not args.no_build:
            sys.stderr.write("dashboard: %s missing - building (make -C web host)\n" % b)
            subprocess.check_call(["make", "-C", here, "host"], stdout=sys.stderr)
        if not os.path.exists(b):
            raise RuntimeError("%s not found (build it: make -C web %s)" % (b, "host" if args.mode == "host" else "qnx"))
        return [b] + extra

    bridge = Bridge(argv_factory, "QNX target" if (args.mode == "qnx" and args.ssh) else "local engine")
    Handler.bridge = bridge
    Handler.html_path = os.path.join(here, "index.html")
    Handler.info = {"product": PRODUCT, "mode": args.mode, "ssh": args.ssh or None,
                    "host": platform.node(), "python": platform.python_version()}
    try:
        srv = Server((args.bind, args.port), Handler)
    except OSError as e:
        sys.exit("dashboard: cannot bind %s:%d: %s" % (args.bind, args.port, e))
    srv.verbose = args.verbose

    done = threading.Event()

    def on_signal(signum, _frame):
        done.set()

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    bridge.start()
    threading.Thread(target=srv.serve_forever, kwargs={"poll_interval": 0.2}, daemon=True).start()
    shown = "127.0.0.1" if args.bind in ("0.0.0.0", "") else args.bind
    print("%s dashboard  mode=%s%s  ->  http://%s:%d/   (Ctrl-C to stop)" %
          (PRODUCT, args.mode, " ssh=" + args.ssh if args.ssh else "", shown, srv.server_address[1]), flush=True)
    while not done.wait(0.25):
        pass
    print("\nshutting down...", flush=True)
    srv.stopping.set()
    bridge.shutdown()
    srv.shutdown()
    srv.server_close()
    print("bye", flush=True)


if __name__ == "__main__":
    main()
