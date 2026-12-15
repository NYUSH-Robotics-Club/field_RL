#!/bin/sh
set -eu
systemctl --user start rm-sim.service
if ! python3 "$(dirname "$0")/room_access.py" open; then
  notify-send "RM Sim" "服务尚未就绪，请检查房间密钥和服务日志" || true
  exit 1
fi
