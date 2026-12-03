#!/bin/sh
# rg_start.sh - bring up ReflexGate on the QNX 8.0 target.
#
#   sudo sh ./rg_start.sh               # QPLMS if 'plms' is available, else standalone
#   sudo sh ./rg_start.sh qplms         # force QPLMS (QNX 8.0 launch & monitor service)
#   sudo sh ./rg_start.sh standalone    # quick QEMU mode: tiny sh supervisor restarts workers
#
# Root is needed only to START the services (resmgr_attach on /dev, name_attach,
# SCHED_FIFO 50). Clients (rg_sim_demo, rg_bench, rg_ctl) then run as any user:
# /dev/reflexgate is mode 0666.
#
# Env overrides: RG_DIR (default: this script's directory)
#   PLMS_T=plms_t     on a secpol image: start plms in its type (secpol/qplms_base.secpol)
#   AI_ARGS="-P 20"   PD_ARGS="-P 35"   RD_ARGS="-P 50"
#   e.g. AI_ARGS="-P 20 -j 3000 -p 30" adds 3 ms jitter to 30 % of inferences

RG_DIR=${RG_DIR:-$(cd "$(dirname "$0")" && pwd)}
AI_ARGS=${AI_ARGS:-"-P 20"}
PD_ARGS=${PD_ARGS:-"-P 35"}
RD_ARGS=${RD_ARGS:-"-P 50"}
MODE=${1:-auto}
QPLMS_DIR=${QPLMS_DIR:-/tmp/qplms}      # where plms/plmsctrl/libplms.so.1 were copied from the SDP
PATH="$RG_DIR:$QPLMS_DIR:$PATH"; export PATH
LD_LIBRARY_PATH="$RG_DIR:$QPLMS_DIR:${LD_LIBRARY_PATH:-}"; export LD_LIBRARY_PATH

for b in reflexgate_d rg_policy_ai rg_policy_pd rg_sim_demo rg_bench rg_ctl; do
    [ -x "$RG_DIR/$b" ] || { chmod +x "$RG_DIR/$b" 2>/dev/null; }
    [ -x "$RG_DIR/$b" ] || { echo "[err] missing $RG_DIR/$b (run 'make deploy' on the host)"; exit 1; }
done

if [ -e /dev/reflexgate ]; then
    echo "[info] /dev/reflexgate already exists - run 'sh $RG_DIR/rg_stop.sh' first to restart"
    exit 0
fi

if ! pidin -p slogger2 >/dev/null 2>&1; then
    echo "[warn] slogger2 not running: slog2 audit goes nowhere (start it with: slogger2 &)"
fi

wait_path() {   # $1 path  $2 tenths of a second
    i=0
    while [ ! -e "$1" ] && [ $i -lt "$2" ]; do sleep 1; i=$((i+10)); done
    [ -e "$1" ]
}

if [ "$MODE" = "auto" ]; then
    if command -v plms >/dev/null 2>&1; then MODE=qplms; else MODE=standalone; fi
fi

if [ "$MODE" = "qplms" ]; then
    command -v plms >/dev/null 2>&1 || {
        echo "[err] 'plms' not found on the target. It ships with the SDP; on the host run:"
        echo "      find \$QNX_TARGET/x86_64 -name 'plms*' -o -name 'libplms*'"
        echo "      then scp plms, plmsctrl and libplms.so* into $RG_DIR and re-run."
        echo "      (or: sudo sh $RG_DIR/rg_start.sh standalone)"
        exit 1
    }
    CONF="$RG_DIR/reflexgate.conf"
    if [ "$RG_DIR" != "/tmp/reflexgate" ] || [ "$AI_ARGS$PD_ARGS$RD_ARGS" != "-P 20-P 35-P 50" ]; then
        CONF="$RG_DIR/reflexgate.run.conf"
        sed -e "s#/tmp/reflexgate#$RG_DIR#g" \
            -e "s#args     = \"-P 20\"#args     = \"$AI_ARGS\"#" \
            -e "s#args     = \"-P 35\"#args     = \"$PD_ARGS\"#" \
            -e "s#args     = \"-P 50\"#args     = \"$RD_ARGS\"#" \
            "$RG_DIR/reflexgate.conf" > "$CONF"
    fi
    PLMS_OPTS=""; [ -n "${PLMS_T:-}" ] && PLMS_OPTS="-t $PLMS_T"   # secpol image: plms -t plms_t
    echo "[qplms] plms $PLMS_OPTS -s reflexgate $CONF"
    # shellcheck disable=SC2086
    plms $PLMS_OPTS -s reflexgate "$CONF" > /tmp/plms_reflexgate.log 2>&1 &
    wait_path /dev/reflexgate 80 || { echo "[err] /dev/reflexgate did not appear; check: slog2info | grep -i plms"; exit 1; }
    plmsctrl listall
else
    echo "[standalone] sh supervisor loops (QPLMS-style restart on crash, 1 s back-off)"
    rm -f "$RG_DIR/.stop"
    supervise() {   # $1 = name, rest = command line
        n=$1; shift
        ( while [ ! -f "$RG_DIR/.stop" ]; do
              "$@"
              rc=$?
              [ -f "$RG_DIR/.stop" ] && break
              echo "[supervisor] $n exited (status $rc) - restarting"
              sleep 1
          done ) &
    }
    # shellcheck disable=SC2086
    supervise rg_policy_pd "$RG_DIR/rg_policy_pd" $PD_ARGS
    wait_path /dev/name/local/reflexgate_pd 50
    # shellcheck disable=SC2086
    supervise rg_policy_ai "$RG_DIR/rg_policy_ai" $AI_ARGS
    wait_path /dev/name/local/reflexgate_ai 50
    # shellcheck disable=SC2086
    supervise reflexgate_d "$RG_DIR/reflexgate_d" $RD_ARGS
    wait_path /dev/reflexgate 50 || { echo "[err] /dev/reflexgate did not appear; check: slog2info -b reflexgate_d"; exit 1; }
fi

sleep 1
ls -l /dev/reflexgate /dev/name/local/reflexgate_ai /dev/name/local/reflexgate_pd 2>/dev/null
echo
"$RG_DIR/rg_ctl" probe 3
cat <<MSG

ReflexGate is up ($MODE). As a normal user (no sudo):
  $RG_DIR/rg_sim_demo          # live dashboard (keys at the bottom)
  $RG_DIR/rg_sim_demo -s       # scripted 9-scene walkthrough for the video
  $RG_DIR/rg_bench -n 20000    # p50/p99/p99.9/max under full CPU load
  $RG_DIR/rg_ctl stats ; $RG_DIR/rg_ctl audit
  slog2info -b reflexgate_d    # authority / safety audit log
Stop: sudo sh $RG_DIR/rg_stop.sh
MSG
