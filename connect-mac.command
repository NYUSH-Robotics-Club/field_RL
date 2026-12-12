#!/bin/sh
set -eu
profile=${RM_SIM_SSH:-lenovo-ubuntu}
case "$profile" in ""|-*|*[!a-zA-Z0-9_.@-]*) echo "Check RM_SIM_SSH" >&2; exit 2 ;; esac
host=$(ssh -G "$profile" 2>/dev/null | awk '$1=="hostname"{print $2;exit}')
ssh -o BatchMode=yes -o ConnectTimeout=8 "$profile" 'cd ~/rm-sim && sh deploy/peer.sh'
url="http://$host:8765/"
for n in $(seq 1 18); do
  if curl --noproxy '*' --max-time 2 --silent --fail "${url}api/status" >/dev/null; then
    echo "$url"
    if [ "${1:-}" != "--no-open" ]; then open "$url"; fi
    exit 0
  fi
  sleep .35
done
echo 'LAN service unavailable. Use http://127.0.0.1:8765/ on the Lenovo.'
exit 1
