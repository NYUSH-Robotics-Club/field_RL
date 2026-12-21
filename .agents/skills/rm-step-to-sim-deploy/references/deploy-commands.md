# Command Reference: Build, Audit, Test, VR & Dual-Host Deploy

All commands assume repo root `/Users/jin/Documents/ChatGPT/Infantry/filed_RL` and Python `.venv-Darwin/bin/python` (macOS) or `~/rm-sim/.venv-Linux/bin/python` (Ubuntu).

---

## 1. Deterministic STEP Build & Audits

```bash
# Rebuild Heavy purely from staged STEP (added_kg must equal 0.0)
.venv-Darwin/bin/python tools/build_heavy.py \
  /Users/jin/Documents/ChatGPT/Infantry/Heavy-CAD/heavy.STEP \
  --dest local-models

# Generic annotated STEP importer (for any new custom CAD robot)
.venv-Darwin/bin/python tools/import_cad_robot.py <robot>.STEP --out profiles/<robot>

# Audit raw STEP collision clearances along the arm path & eye-in-hand lens sweep
.venv-Darwin/bin/python tools/heavy_path_audit.py
.venv-Darwin/bin/python -m tools.heavy_wrist_audit
```

---

## 2. Verification Suites (Zero Failures / Zero Skips Gate)

```bash
# 1) Full Mac Python regression suite
.venv-Darwin/bin/python -m unittest discover -s tests -p "test_*.py" -v

# 2) Targeted Heavy suites (CAD, workbench, VR arm, 42 mm launcher, 5-case dock loads)
.venv-Darwin/bin/python -m unittest \
  tests/test_heavy_cad_and_arm.py \
  tests/test_heavy_workbench.py \
  tests/test_heavy_vr_arm.py \
  tests/test_heavy_42mm_launcher.py \
  tests/test_heavy_dock_loads.py -v

# 3) Node.js + real Chrome UI suite (auto-finds Playwright/uv Node if needed)
NODE="$(ls -1d "$HOME"/.cache/uv/archive-v0/*/playwright/driver/node 2>/dev/null | head -n 1)" \
  .venv-Darwin/bin/python tools/check_live_ui.py

# 4) Remote Linux/Lenovo headless EGL regression
ssh lenovo-ubuntu 'cd ~/rm-sim && MUJOCO_GL=egl ~/rm-sim/.venv-Linux/bin/python -m unittest \
  tests/test_heavy_cad_and_arm.py tests/test_heavy_workbench.py \
  tests/test_heavy_vr_arm.py tests/test_heavy_42mm_launcher.py \
  tests/test_heavy_dock_loads.py tests/test_odin1_zero_cheat.py -v'
```

---

## 3. Sim-to-Real-to-Sim Live WASM Flashing & Room Links

```bash
# Print / open ready-to-share authenticated room URLs (Mac & Lenovo)
.venv-Darwin/bin/python tools/room_link.py

# Live flash Heavy EtherCAT C++ control onto seat 2 of the live 8765 match room
.venv-Darwin/bin/python tools/rmsim_cli.py flash profiles/control/heavy_ethercat.cpp \
  --seat 2 --url http://127.0.0.1:8765 \
  --key-file "$HOME/Library/Application Support/NYUSH-RM-Sim/lan.key"
```

---

## 4. Quest 3 VR Teleoperation (One-Click or Manual Bridge)

```bash
# Option A: One-click launcher (Quest 3 USB ADB + tracker hub + mapper + bridge)
.venv-Darwin/bin/python tools/vr_launcher.py start --target mac --seat 2
.venv-Darwin/bin/python tools/vr_launcher.py status
.venv-Darwin/bin/python tools/vr_launcher.py stop

# Option B: Direct ZMQ bridge without modifying VR venv
VR=/Users/jin/Documents/ChatGPT/VR/stage2-repo-20261001
export RM_ROOM_KEY="$(cat "$HOME/Library/Application Support/NYUSH-RM-Sim/lan.key")"
PYTHONPATH="$VR/venv/lib/python3.12/site-packages" \
  .venv-Darwin/bin/python -B tools/vr_heavy_bridge.py \
  --url http://127.0.0.1:8765 --room default --seat 2 --zmq tcp://127.0.0.1:8130
```

---

## 5. Dual-Host Production Deployment & Verification

### Host Inventory
- **Mac LaunchAgent**: `org.nyush.rm-sim.local`, port `8765`, releases in `~/Library/Application Support/NYUSH-RM-Sim/releases/`, key file `~/Library/Application Support/NYUSH-RM-Sim/lan.key`.
- **Lenovo Ubuntu (`ssh lenovo-ubuntu`, `10.209.84.51`)**: user systemd `rm-sim.service`, port `8765`, releases in `~/.local/share/rm-sim/releases/`, key file `~/.config/rm-sim/lan.key`, drop-in `95-lan-key.conf`.

### Reload & Health-Check Sequence
```bash
# Mac reload (preserve all previous releases, recordings, and lan.key)
launchctl bootout "gui/$(id -u)/org.nyush.rm-sim.local" || true
sleep 1
launchctl bootstrap "gui/$(id -u)" "$HOME/Library/LaunchAgents/org.nyush.rm-sim.local.plist"
launchctl kickstart -k "gui/$(id -u)/org.nyush.rm-sim.local"

# Lenovo reload (preserve all previous releases, recordings, lan.key, 95-lan-key.conf)
ssh lenovo-ubuntu 'systemctl --user daemon-reload && systemctl --user restart rm-sim.service && systemctl --user is-active rm-sim.service'

# Verify 403 unauthenticated / 200 authenticated + Heavy seats 2 & 5 on both hosts
KEY="$(cat "$HOME/Library/Application Support/NYUSH-RM-Sim/lan.key")"
for HOST in 127.0.0.1 10.209.84.51; do
  echo "=== $HOST ==="
  curl -s -o /dev/null -w "UNAUTH=%{http_code}\n" "http://$HOST:8765/api/status"
  curl -s "http://$HOST:8765/api/status?key=$KEY" | python3 -c \
    "import sys,json; d=json.load(sys.stdin); print('ok:', d.get('ok'), d.get('field'), d.get('profile'), 'heavySeats:', sorted(d.get('heavySeats',{}).keys()))"
done
```
