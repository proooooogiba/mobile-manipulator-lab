#!/usr/bin/env bash
set -eo pipefail
root=$(cd "$(dirname "$0")" && pwd)
cd "$root"
rover=${ARDUROVER:-"$root/.deps/ardurover"}
proxy=${MAVPROXY:-"$root/.deps/mav/bin/mavproxy.py"}
if [[ ! -x "$rover" || ! -x "$proxy" ]]; then
    echo "Установите SITL и MAVProxy командой ./tools/install.sh" >&2
    exit 1
fi
mkdir -p run/sitl
cd run/sitl
"$rover" --model JSON --sim-address=127.0.0.1 --home=-35.363261,149.165230,584,90 \
    --defaults "$root/wildthumper.parm" --wipe >rover.log 2>&1 &
pid=$!
trap 'kill "$pid" 2>/dev/null || true; wait "$pid" 2>/dev/null || true' EXIT
export PYTHONPATH="$root/tools${PYTHONPATH:+:$PYTHONPATH}"
"$proxy" --load-module=lab_log --master=tcp:127.0.0.1:5760 --retries=15 \
    --default-modules=log,wp,rally,fence,ftp,param,arm,mode,rc,cmdlong,battery,output --out=127.0.0.1:14550 "$@"
