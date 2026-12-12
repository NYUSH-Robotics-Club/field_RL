#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
[ "$PWD" = "$HOME/rm-sim" ] || { echo 'Expected installation in ~/rm-sim'; exit 1; }
export PATH="$HOME/.local/share/rm-sim:$HOME/.local/bin:$PATH"
UV_PROJECT_ENVIRONMENT=.venv-Linux uv sync --locked --python 3.12
mkdir -p "$HOME/.config/systemd/user" "$HOME/.local/share/applications"
install -m 644 deploy/rm-sim.service "$HOME/.config/systemd/user/rm-sim.service"
cat > "$HOME/.local/share/applications/rm-sim.desktop" <<DESKTOP
[Desktop Entry]
Type=Application
Name=RM Sim 2027
Comment=MuJoCo driving practice
Exec="$HOME/rm-sim/deploy/launch.sh"
Icon=applications-engineering
Categories=Education;
Terminal=false
DESKTOP
systemctl --user daemon-reload
systemctl --user restart rm-sim.service
