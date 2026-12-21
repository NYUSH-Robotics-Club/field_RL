# STEP-to-Sim Pipeline Checklist & Hard-Won Pitfalls

Use this checklist whenever importing a new RoboMaster CAD or refactoring an existing vehicle in `field_RL`.

## 1. Required File Artifacts per Built-In CAD Robot

| Layer | Path Pattern | Purpose |
|---|---|---|
| Source CAD | `/Users/jin/Documents/ChatGPT/Infantry/<Robot>-CAD/<robot>.STEP` | Immutable AP214/AP203 STEP staged outside WeChat TCC folder |
| Converter | `tools/build_<robot>.py` (or `tools/import_cad_robot.py`) | Deterministic OpenCascade STEP → GLB + JSON builder |
| Visual & Physics Model | `local-models/<robot>.glb`, `<robot>-model.json`, `<robot>-budget.json` | Decimated display meshes, group masses/inertias, part-level audit ledger |
| Turret / Launcher Spec | `local-models/<robot>-head-geometry.json`, `<robot>-shooter.json` | Pivots, muzzle tip, 17 mm / 42 mm ballistic & referee rules |
| Physics & Arm Modules | `arena/<robot>.py`, `arena/<robot>_arm.py`, `arena/<robot>_vr.py`, `arena/<robot>_dock.py` | MuJoCo XML assembly, IK, VR teleop, 6-DOF `J^T λ` interface load sensor |
| Control Firmware | `profiles/control/<robot>_ethercat.cpp`, `profiles/<robot>-ethercat.json` | `drive.h` v1 offline EtherCAT C++ + WASM hot-flash target |
| Frontend Rendering | `web/arena.js`, `web/operator.js`, `web/vehicles.js`, `web/app.js` | Articulated hierarchy, world-space detached payload, `M` / `O` HUD, `I` workspace, `V` wrist cam |
| Verification Suites | `tests/test_<robot>_*.py`, `tests/test_<robot>_ui.mjs`, `tools/<robot>_path_audit.py`, `tools/<robot>_wrist_audit.py` | Mass, clearances, 5-case dock loads, VR bridge, launcher, real Chrome UI |
| Engineering Docs | `docs/<ROBOT>_REPORT.md`, `docs/<ROBOT>_STATUS.md`, `docs/screenshots/<robot>/*.png` | Quantitative measurements, CAD risks, Sim-to-Real gap disclosure |

---

## 2. Critical Pitfalls Discovered on Heavy (`底盘放大版.STEP`)

Check every item below before declaring a new robot ready:

1. **WeChat TCC sandbox failure**: Copying directly from `~/Library/Containers/com.tencent.xinWeChat/...` raises `Operation not permitted`. Always ask the user to drag the STEP to Desktop or a normal folder first, then stage it into a permanent CAD directory.
2. **Never synthesize visual hardware (`added_kg > 0`)**: Adding procedural pedestals, stow stands, bridge posts, or pickup lugs violates CAD fidelity and confuses mechanical engineers. Keep `added_kg = 0.0` strictly.
3. **Orphaned / floating STEP sub-parts**: Always inspect each wheel/link group's mass symmetry and spatial bounds. On Heavy, `p80` (190 g track drive wheel) floated 18.5 mm outside `Wheel2`; excluding it restored exact 4-wheel symmetry (`0.504070 kg`, 3,584 triangles each).
4. **Verify detachable vs permanent segmentation early**: AP214 STEP exports often share one uniform RGB color across all parts. Explicitly confirm with the designer which subassemblies detach (Heavy: ONLY orange handle `p42` + black 42 mm launcher `1.652 kg`) and which stay permanent (white magazine, equipment bay, truss, `YawCradle`/`PitchCradle`).
5. **Never grip rotating drivetrain parts**: Grabbing the friction wheel rubber ring (`p84`) produced a 184.7 mm cantilever lever arm and `11.058 N·m` gripper torque. Retargeting onto the dedicated `10 × 10 mm` `p42` handle dropped peak gripper torque 18× to `0.629 N·m`.
6. **Official field workbench vs fake map props**: On RMUL 2027 3v3 (`ul3`), use the official `red_corner` / `blue_corner` workbench (`Z = 0.403 m`, `750 × 450 mm`, 50 mm chamfers) directly from `fields/ul3.glb`. Never add extra tables to the field.
7. **Referee lock & zero-stat traps in `world.py` / `rmul.py`**:
   - Remove any legacy zero-stat override (`allowance=0, heat=0, cooling=0, speed=0`) once a launcher is installed.
   - Sync physical latch state (`head_mounted`) into `Match.workbench()` / `seat.installed` so `lock_reason = 'module'` clears cleanly upon mounting.
8. **Multi-box collisions vs single bounding box**: Wrapping an entire chassis or turret in one bounding box blocks narrow corridors and corrupts Odin1 LiDAR raycasts in mixed rooms. Always split into open structural contact boxes.
9. **Stale browser tabs after GLB / schema redeploys**: If an operator keeps an old tab open across a backend deploy that changes GLB node counts or joint names, WebSocket auto-reconnect can mix old JS/GLB with new state packets (and an old background tab holds `admin`, leaving a new foreground tab in `0 Hz` spectator mode). Always close extra tabs and hard-refresh (`Cmd + Shift + R`).
10. **Honest Sim-to-Real disclosure**: Explicitly document in `<ROBOT>_STATUS.md` wherever the simulator uses:
    - Estimated densities / BOM lumps instead of weighed real parts;
    - Kinematic `weld` grasp + `6 mm` `align` snap / `65 mm` `stage_correction` instead of friction contact + zero-truth camera vision;
    - Simulated dual-wheel launcher dynamics instead of real motor compression/feeding hardware;
    - Any rule nuances (e.g., RMUL §3.3.6 upgrade-after-first-shot vs immediate upgrade on latch).

---

## 3. CAD Defect & Structural Stress Checklist

Before approving a real-robot CAD for fabrication, run and document:
- [ ] **Bolt-circle / clocking alignment** between mating rings (e.g., Heavy `p44` vs `p287` Ø80 mm circle clocked off by `16.6408°`).
- [ ] **Minimum bearing wall thickness** at counterbores/flanges (e.g., Heavy upper plate `1 mm` residual thickness).
- [ ] **Sliding rail nominal clearance & interference** (e.g., Heavy `p25` 100 mm rail zero clearance, `p22`/`p126` 0.151 mm overlap).
- [ ] **5-case 6-DOF interface loads** (`F_axial`, `F_shear`, `M_bending`, `M_torsion`) at 500 Hz, checking wall-impact envelope with ≥ 2× safety factor.
- [ ] **Eye-in-hand camera sweep clearance** across H stroke, manual rises, and standby box (`tools/heavy_wrist_audit.py`).
