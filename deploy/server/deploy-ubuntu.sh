#!/usr/bin/env bash
# Run as the Ubuntu login user from a checkout of the release to deploy.
set -euo pipefail
umask 077
export PATH="$HOME/.local/share/rm-sim:$HOME/.local/bin:$PATH"
cd "$(dirname "$0")/../.."
base="$HOME/.local/share/rm-sim"
units="$HOME/.config/systemd/user"
unit="$units/rm-sim.service"
override="$unit.d/zz-rm-sim-release.conf"
mkdir -p "$base/releases" "$base/recordings" "$unit.d"
exec 9>"$base/deploy.lock"
flock -n 9 || { echo 'Another deployment is running' >&2; exit 1; }
systemctl --user show-environment >/dev/null

if [[ $# == 0 ]]; then
    rev=$(git rev-parse --verify HEAD)
    release=$(mktemp -d "$base/releases/${rev:0:12}.XXXXXXXX")
    git archive "$rev" | tar -xf - -C "$release"
    (
        cd "$release"
        export UV_PROJECT_ENVIRONMENT=.venv-Linux
        uv sync --locked --python 3.12
        .venv-Linux/bin/python -B -m unittest tests/test_mixed_fleet.py tests/test_odin1_zero_cheat.py
    )
    touch "$release/.prepared"
elif [[ $# == 2 && $1 == --rollback && $2 =~ ^[0-9a-f]{12}\.[[:alnum:]]{8}$ ]]; then
    release="$base/releases/$2"
    [[ -f "$release/.prepared" && -x "$release/.venv-Linux/bin/python" ]] || {
        echo 'Release missing or incomplete' >&2; exit 1;
    }
else
    echo "Usage: $0 [--rollback RELEASE_DIRECTORY_NAME]" >&2
    exit 2
fi

# Keep existing local settings and earlier drop-ins. Replace only our own file.
backup=$(mktemp -d "$base/config.XXXXXXXX")
if [[ -f "$unit" ]]; then cp "$unit" "$backup/service"; fi
if [[ -f "$override" ]]; then cp "$override" "$backup/override"; fi
active=0
if systemctl --user is-active --quiet rm-sim.service; then active=1; fi
restore() {
    echo "Switch failed. Restoring previous configuration from $backup" >&2
    if [[ -f "$backup/override" ]]; then
        cp "$backup/override" "$override"
    else
        rm -f "$override"
    fi
    if [[ ! -f "$backup/service" ]]; then rm -f "$unit"; fi
    systemctl --user daemon-reload
    if [[ $active == 1 ]]; then
        systemctl --user restart rm-sim.service
    else
        systemctl --user stop rm-sim.service || true
    fi
}
trap restore EXIT
if [[ ! -e "$unit" ]]; then install -m 600 "$release/deploy/server/rm-sim.service.example" "$unit"; fi
sed "s/@RELEASE@/${release##*/}/g" "$release/deploy/server/rm-sim-override.conf.example" > "$override.new"
mv "$override.new" "$override"
systemctl --user daemon-reload
systemctl --user restart rm-sim.service
for attempt in {1..60}; do
    pid=$(systemctl --user show rm-sim.service -p MainPID --value)
    if [[ "$pid" != 0 && "$(readlink "/proc/$pid/cwd")" == "$release" ]] &&
       curl --noproxy '*' -fs --max-time 2 http://127.0.0.1:8765/api/status |
       python3 -c 'import json,sys; s=json.load(sys.stdin); sys.exit(not (s["ok"] and s["field"]=="ul3" and s["profile"]=="mixed"))' 2>/dev/null; then
        trap - EXIT
        echo "Active release: ${release##*/}  |  Previous settings: $backup"
        exit 0
    fi
    sleep 0.5
done
echo 'Health check failed. See journalctl --user -u rm-sim.service -n 50' >&2
exit 1
