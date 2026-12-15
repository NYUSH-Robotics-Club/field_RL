#!/bin/sh
# Run privately on the Ubuntu host. stdout contains the organizer's invitation.
set -eu
umask 077
exec 9>"${XDG_RUNTIME_DIR:-/run/user/$(id -u)}/rm-sim-session.lock"
flock -x 9
exec python3 "$(dirname "$0")/room_access.py" enable "$@"
