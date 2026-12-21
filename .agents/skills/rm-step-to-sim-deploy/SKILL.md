---
name: rm-step-to-sim-deploy
description: >-
  End-to-end portable workflow for turning a RoboMaster robot STEP CAD assembly
  (such as Heavy Infantry / Sentry / Cross-tunnel Infantry) into a pure-CAD
  MuJoCo simulation model, integrating arm/turret/launcher physics, RMUL 2027
  referee interlocks, EtherCAT/WASM live flashing, Quest VR teleop, multi-host
  verification, and production deployment in NYUSH field_RL. Use when importing
  a new robot STEP file, rebuilding or re-segmenting an existing CAD robot, or
  migrating the STEP-to-sim-to-training pipeline to a new vehicle or machine.
---

# RoboMaster STEP-to-Sim-to-Training Deployment Skill

This skill codifies the complete, repeatable pipeline validated on the NYUSH Robotics Club **Heavy Infantry (`heavy`, `底盘放大版.STEP`)** robot in `field_RL`. Follow every phase in order and do not skip verification gates.

Detailed checklists, hard-won failure modes, and exact command templates live in:
- [Pipeline Checklist & Pitfalls](./references/pipeline-checklist.md)
- [Command Reference & Dual-Host Deploy](./references/deploy-commands.md)

---

## Core Engineering Invariants

1. **Zero synthetic CAD geometry (`added_kg = 0.0`)**: Every visual triangle in `<robot>.glb` must come strictly from the source STEP file. Never synthesize fake pedestals, stands, bridge posts, or pickup lugs on top of the CAD.
2. **Exact mass & first-moment conservation**: When separating turret/arm/detachable modules from `Frame`, subtract moving-part mass and first moment from `Frame` so total vehicle mass, CoM, and 4-wheel suspension preloads remain consistent.
3. **World-independent detachable modules**: Any module that starts detached (e.g., Heavy's modular 42 mm launcher on the RMUL 2027 3v3 workbench) must live in world space when unmounted — never welded to the moving chassis, and never teleported across the arena.
4. **Honest Sim-to-Real boundary**: Clearly distinguish true physics from simulation shortcuts (estimated volume densities vs weighed BOM, kinematic `weld` grasp vs real rubber friction contact, state-corrected positioning vs zero-truth camera vision). Never break `test_odin1_zero_cheat.py` or RGB vision isolation.
5. **Preserve host state on deploy**: Never delete historical releases, recordings, `lan.key`, or systemd drop-ins (`95-lan-key.conf`). Deploy immutable versioned release directories and verify 100% SHA-256 parity across hosts.

---

## Phase 0: STEP Intake & Geometry Audit

1. **Stage outside OS-protected folders**: On macOS, never read directly from WeChat (`~/Library/Containers/...`) due to TCC sandboxing. Stage the source STEP into a clean project path (e.g. `<cad_dir>/<robot>.STEP`) and record its SHA-256 hash.
2. **Inspect the STEP product tree with OpenCascade**:
   - Count product definitions, leaf instances, and raw triangles.
   - Check whether the STEP contains material densities or distinct RGB colors (AP214 exports often emit uniform color and zero material metadata).
   - **Audit for stray/floating parts**: Check wheel/chassis extremities for orphaned parts (for example, `p80` floating 18.5 mm outside `Wheel2` on Heavy) and record any exclusions transparently in `<robot>-budget.json`.

## Phase 1: CAD Segmentation, Mesh Export & Mass Budget

1. **Confirm movable vs permanent boundaries with the mechanical owner BEFORE coding trajectories**:
   - Fixed chassis (`Frame`), symmetric drive assemblies (`Wheel0..3`, `Carrier0..3`), armor plates (`AM02`), and permanent turret bases (`YawCradle`, `PitchCradle` — e.g., fixed white magazine/equipment bay/truss).
   - Detachable payload (`DetachHead` — e.g., ONLY the orange handle `p42` + black 42 mm modular launcher, NOT fixed white housings).
2. **Build deterministic converter (`tools/build_<robot>.py` or `tools/import_cad_robot.py`)**:
   - Measure solid volumes via OpenCascade BEFORE mesh decimation.
   - Apply explicit material density table + BOM lump overrides (`LUMPS`) for off-the-shelf motors, batteries, wheels, and referee modules; combine inertias via parallel-axis theorem.
   - Export `<robot>.glb`, `<robot>-model.json`, `<robot>-budget.json`, and `<robot>-head-geometry.json` (if modular).
   - Fit multi-box contact geometry (`contact_boxes()`) that preserves open corridors for LiDAR rays and narrow passages instead of one giant bounding box.
3. **Gate**: Re-run the converter twice and assert byte-identical GLB + JSON outputs, `added_kg == 0.0`, symmetric wheel masses/inertias, and exact mass sum vs MuJoCo total mass.

## Phase 2: Kinematics, Manipulation & Coupling-Load Physics (Modular / Armed Robots)

1. **Extract grasp & mating features directly from STEP via OpenCascade**:
   - Never grip rotating or fragile drivetrain components (such as friction wheel rubber rings). Target dedicated structural handles (e.g., `p42`) and verify open clearance + closed pad contact against neighboring parts.
2. **World-space staging & workspace safety**:
   - On RMUL 3v3 (`ul3`), place unmounted detachable modules on the official field workbench (`red_corner` / `blue_corner`, top `Z = 0.403 m` from `fields/ul3.glb` — never add extra tables to the map).
   - Implement analytical IK, joint velocity/acceleration limits, TCP speed limits, and convex workspace/corridor cells with live 3D wireframe overlay (`I` key).
   - Audit the full pickup → lift → transfer → insert → withdraw path against **raw STEP triangles** (e.g., `tools/heavy_path_audit.py`) across nominal and perturbed parking poses.
3. **6-DOF Coupling-Interface Force & Torque Sensing (`arena/<robot>_dock.py`)**:
   - After `mj_step2`, extract active equality weld constraint multipliers and project via `mj_mulJacTVec` (`J^T λ`) onto the mating interface (and translated to the grip point while carrying).
   - Stress-test 5 mandatory load cases at 500 Hz: (A) static cantilever, (B) seating/latching, (C) acceleration / braking / spin / wall impact, (D) rapid turret slewing, (E) launcher recoil. Publish `dock_load` in telemetry, `/api/status`, and the `M` HUD panel.

## Phase 3: Gimbal, Launcher & RMUL 2027 Referee Integration

1. **Launcher & 2-axis gimbal (`local-models/<robot>-shooter.json`, `arena/<robot>.py`)**:
   - Configure projectile spec (17 mm small or 42 mm large), pool/chain bodies, contact exclusions, and balanced pitch CoM.
   - Enforce strict hardware interlocks: keep turret centered and `shooter_allowed = False` until the detachable head is latched (`head_mounted == True`) and the arm has withdrawn to standby.
2. **Referee & mixed-fleet integration (`arena/world.py`, `arena/rmul.py`)**:
   - Never leave stale zero-stat overrides in `world.py` (`heat=0, cooling=0, speed=0`).
   - Sync physical `head_mounted` latch transitions directly with `Match.workbench(seat, installed, at_bench=...)` so `'module'` lock clears on mount and re-engages on detach.
   - Support both **Free Training** (immediate practice ammo) and **UL3 3v3 Match** (gold exchange via `J` in supply zone), with clear Chinese UI hints when unmounted or at 0 ammo.

## Phase 4: Sim-to-Real-to-Sim Control & VR Teleop

1. **Offline EtherCAT / WASM live flashing**:
   - Port chassis control to `profiles/control/<robot>_ethercat.cpp` using the `drive.h` v1 zero-import WASM ABI (`abi`, `step`, `forward`, `left`, `ccw`, `ecsim_status`, `ecsim_ticks`) and `profiles/<robot>-ethercat.json`.
   - Verify live flashing, 8-parameter tuning, and 12-level rollback into production seats via `tools/rmsim_cli.py`.
2. **VR teleoperation & eye-in-hand camera (optional for armed robots)**:
   - Wire `arena/<robot>_vr.py` + `tools/vr_heavy_bridge.py` (ZMQ / HTTP mapper / UDP / WS / JSONL replay) with clutch relative indexing, wrist pitch/yaw offsets, 150 ms tracking-loss watchdog, and `tools/vr_launcher.py` one-click Quest 3 ADB reverse orchestration.
   - Add eye-in-hand wrist view (`V` cycle + `Shift+P` PiP) and run optical clearance audit (`tools/heavy_wrist_audit.py`).

## Phase 5: Multi-Layer Verification Gates

Run all gates before committing or deploying (exact commands in [deploy-commands.md](./references/deploy-commands.md)):
1. **Mac full Python suite**: `unittest discover -s tests -p "test_*.py"` — 0 failures, 0 skips (including CAD/mass, workbench, VR arm, 42 mm launcher, dock loads, RMUL 2027 rules, Odin1 zero-cheat AST, RGB vision isolation).
2. **Node.js + real Chrome suite**: `tools/check_live_ui.py` — 0 failures; capture fresh Chrome screenshots (`stowed`, `assembling`, `mounted`, `firing`, `wrist`, close-up wheel/joint checks) and inspect them visually.
3. **Remote GPU headless EGL suite** (on Linux host): run EGL tests + offscreen 1080p render self-check.
4. **Live Chrome firing smoke test**: verify both UL3 Match (`H` mount → `J` exchange → fire) and Free Training (`H` mount → fire), confirming launch speed, heat increment, ammo decrement, and 200 HP damage.

## Phase 6: Git Branch Sync & Production Dual-Host Deployment

1. **Git hygiene**:
   - Commit cleanly on `main` (keep private/local untracked files untouched unless explicitly requested).
   - Sync and push `main` plus maintained topic branches (`infantry`, `vision`, `cross_tunnel`) while preserving their `BRANCH_README.md` / `BRANCH_FILES.txt`, then switch back to `main`.
2. **Dual-host immutable deployment (`--field ul3 --profile mixed --max-rooms 4`)**:
   - Deploy to **Mac** (`org.nyush.rm-sim.local`, `127.0.0.1:8765`, `launchctl bootout` → `sleep 1` → `bootstrap` → `kickstart -k`) and **Linux/Lenovo** (`rm-sim.service`, `10.209.84.51:8765`, `systemctl --user restart`).
   - Verify 100% file SHA-256 parity across both release directories, preserved previous releases/recordings/`lan.key`/`95-lan-key.conf`, unauthenticated `/api/status` HTTP `403`, authenticated `/api/status` HTTP `200` with full telemetry, and remind operators to hard-refresh (`Cmd+Shift+R`) with a single tab after model updates.
