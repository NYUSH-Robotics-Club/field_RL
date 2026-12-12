#!/bin/sh
set -eu
cd "$(dirname "$0")"
src=deploy/mac-pair
app="$HOME/Library/Application Support/RM Sim/RM Sim 双客户端.app"
bin="$app/Contents/MacOS/RMPair"
if [ ! -x "$bin" ] || [ "$src/main.swift" -nt "$bin" ] || [ "$src/pair.js" -nt "$bin" ] || [ "$src/Info.plist" -nt "$bin" ]; then
    mkdir -p "$app/Contents/MacOS" "$app/Contents/Resources"
    cp "$src/Info.plist" "$app/Contents/"
    cp "$src/pair.js" "$app/Contents/Resources/"
    /usr/bin/swiftc "$src/main.swift" -o "$bin"
    /usr/bin/codesign --force --sign - "$app"
fi
url="$(sh connect-mac.command --no-open | tail -n 1)"
case "$url" in http://*:8765/) open "$app" --args "$url" ;; *) exit 1 ;; esac
