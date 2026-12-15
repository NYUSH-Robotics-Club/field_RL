#!/bin/sh
# Allow the current LAN workstation for this login only. No SSH service changes.
set -eu
cfg="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}/rm-sim-session"
umask 077
exec 9>"$cfg.lock"
flock -x 9
force=false
if [ "${1:-}" = "--force" ]; then force=true; shift; fi
if [ "$force" = false ] && [ -f "$cfg" ] && grep -q -- '--lan-key-file' "$cfg"; then
  echo "Managed group session active. Use --force only after ending the group session." >&2
  exit 1
fi
case "${1:-}" in ""|--local) ;; *) echo "Usage: peer.sh [--force] [--local]" >&2; exit 2 ;; esac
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
