#!/bin/sh
# Allow the current LAN workstation for this login only. No SSH service changes.
set -eu
cfg="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}/rm-sim-session"
umask 077
if [ "${1:-}" = "--local" ]; then
  rm -f "$cfg"
  systemctl --user restart rm-sim.service
  exit
fi
peer="${SSH_CONNECTION%% *}"
python3 -c 'import ipaddress,sys;ip=ipaddress.IPv4Address(sys.argv[1]);sys.exit(0 if ip.is_private else 1)' "$peer"
printf 'RM_SESSION_OPTIONS=--peer %s\n' "$peer" > "$cfg.new"
if ! cmp -s "$cfg" "$cfg.new"; then
  mv "$cfg.new" "$cfg"
  systemctl --user restart rm-sim.service
else
  rm -f "$cfg.new"
  systemctl --user start rm-sim.service
fi
