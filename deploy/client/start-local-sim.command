#!/bin/zsh
set -eu
umask 077
label=org.nyush.rm-sim.local
base="$HOME/Library/Application Support/NYUSH-RM-Sim"
plist="$base/$label.plist"
domain="gui/$(id -u)"
url=http://127.0.0.1:8765
repo=${RM_SIM_REPO:-${0:A:h:h:h}}
venv=${RM_SIM_VENV:-$repo/.venv-Darwin}
case "${1:-}" in
    ""|--update) ;;
    *) echo "Usage: $0 [--update]" >&2; exit 2 ;;
esac
mkdir -p "$base/logs" "$base/recordings"
if [[ ! -f "$plist" || ${1:-} == --update ]]; then
    if [[ ! -x "$venv/bin/python" || ! -f "$repo/server.py" ]]; then
        echo "请先在仓库根目录执行 UV_PROJECT_ENVIRONMENT=.venv-Darwin uv sync --locked --python 3.12" >&2
        exit 1
    fi
    template="${0:A:h}/$label.plist.example"
    tmp=$(mktemp "$base/.plist.XXXXXXXX")
    trap 'rm -f "$tmp"' EXIT
    "$venv/bin/python" - "$template" "$tmp" "$repo" "$venv" "$base" <<'PY'
from pathlib import Path
import plistlib
import re
import sys

src, dest, *paths = sys.argv[1:]
values = dict(zip(("REPO", "VENV", "BASE"), (str(Path(p).resolve()) for p in paths)))
config = plistlib.loads(Path(src).read_bytes())
def expand(value):
    return re.sub(r"@(REPO|VENV|BASE)@", lambda m: values[m[1]], value)
for key in ("WorkingDirectory", "StandardErrorPath", "StandardOutPath"):
    config[key] = expand(config[key])
config["ProgramArguments"] = list(map(expand, config["ProgramArguments"]))
Path(dest).write_bytes(plistlib.dumps(config))
PY
    plutil -lint "$tmp"
    if [[ -f "$plist" ]]; then
        cp -p "$plist" "$plist.bak-$(date +%Y%m%d-%H%M%S)"
    fi
    if launchctl print "$domain/$label" >/dev/null 2>&1; then
        launchctl bootout "$domain/$label"
    fi
    mv "$tmp" "$plist"
fi
if ! launchctl print "$domain/$label" >/dev/null 2>&1; then
    launchctl bootstrap "$domain" "$plist"
else
    launchctl kickstart "$domain/$label"
fi
for i in {1..60}; do
    if launchctl print "$domain/$label" | grep -q 'state = running' &&
       curl --noproxy '*' -fs --max-time 2 "$url/api/status" | grep -q '"ok": true'; then
        exec /usr/bin/open "$url/"
    fi
    sleep .25
done
echo "本地仿真服务未就绪，请查看 $base/logs/local-error.log" >&2
exit 1
