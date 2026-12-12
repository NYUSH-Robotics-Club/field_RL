#!/bin/sh
set -eu
systemctl --user start rm-sim.service
i=0
until wget --no-proxy -q -O /dev/null http://127.0.0.1:8765/api/status; do
  i=$((i+1))
  if [ "$i" -gt 80 ]; then
    notify-send "RM Sim" "服务尚未就绪，请查看 journalctl --user -u rm-sim" || true
    exit 1
  fi
  sleep .25
done
exec xdg-open http://127.0.0.1:8765/
