#!/bin/sh
# rg_stop.sh - stop ReflexGate (QPLMS or standalone).   sudo sh ./rg_stop.sh
RG_DIR=${RG_DIR:-$(cd "$(dirname "$0")" && pwd)}
QPLMS_DIR=${QPLMS_DIR:-/tmp/qplms}
PATH="$RG_DIR:$QPLMS_DIR:$PATH"; export PATH
LD_LIBRARY_PATH="$QPLMS_DIR:${LD_LIBRARY_PATH:-}"; export LD_LIBRARY_PATH
touch "$RG_DIR/.stop" 2>/dev/null                    # standalone supervisors exit
if command -v plmsctrl >/dev/null 2>&1 && pidin -p plms >/dev/null 2>&1; then
    echo "[qplms] plmsctrl stop reflexgate ; plmsctrl shutdown"
    plmsctrl stop reflexgate 2>/dev/null
    plmsctrl shutdown 2>/dev/null
fi
slay -f reflexgate_d rg_policy_ai rg_policy_pd 2>/dev/null
sleep 1
rm -f "$RG_DIR/.stop"
[ -e /dev/reflexgate ] && echo "[warn] /dev/reflexgate still present" || echo "[ok] ReflexGate stopped"
