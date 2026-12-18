# 重装 · Heavy CAD, VR arm and 42 mm module

Select **重装** or either Heavy in the UL3 mixed preset (zero-based seats 2 and 5). Press **H** or **机械臂装头 / 拆头 (H)** once to mount, then again after the arm parks to detach. **M** shows wheel, suspension and joint telemetry. **K** accepts [heavy-ethercat.rmcar.json](../profiles/heavy-ethercat.rmcar.json). **O** opens the operator HUD. Both views show the latch, VR link, workspace clamp and 42 mm lock state. The M panel also shows measured yaw, pitch, launch speed, heat and ammunition.

## VR control and workspace

[The bridge](../tools/vr_heavy_bridge.py) sends calibrated positions over WebSocket `vr_arm` or authenticated `POST /api/vr-arm`. [The arm controller](../arena/heavy_vr.py) maps relative right/forward/up motion to vehicle forward/left/up. Outside O, press **I** for the workspace or **L** for keyboard jog. Use the arrows and Page Up/Down, **1** for the cradle, **2** for the dock and **Enter** for the jaws. **H** returns to automatic transfer. See the [input contract and manual round trip](heavy-vr-arm-report.md).

The permitted cells span a horizontal shoulder radius of 0.272–0.457083 m, vehicle Z of 0.158–0.460 m and azimuth of −0.705568 to +0.566491 rad. Only the current cell union is reachable. Commands outside it project to the nearest valid point. The reference is limited to 0.18 m/s with 80 ms smoothing. Tracking loss stops motion by 150 ms and requires a fresh clutch engagement. Capture requires the measured tool to be within 6 mm of the seat.

## 42 mm module and interlocks

[Heavy](../arena/heavy.py) loads the [module configuration](../local-models/heavy-shooter.json) and [World](../arena/world.py) assembles a yaw/pitch turret and a large-projectile launcher per seat. The simulator's 2027 values are **42.5 mm**, **44.5 g**, **≤16.5 m/s**, **200 HP** per valid hit and **+100 heat** per shot. The module specifies **100 match rounds**. Free practice starts with **200**. In RMUL 2027 UL3 the referee starts Heavy at **zero issued rounds** and requires a separate workbench confirmation. Pressing H alone grants neither ammunition nor referee approval.

`HeavyCart.head_mounted` controls the mechanical interlock for both VR and automatic transfers. Until latched, yaw and pitch commands are ignored, the turret targets centre and feed and release stay inhibited. Unlocking restores the interlock. The [operator HUD](../web/operator.js) distinguishes an unlatched head from a referee lock. In free practice, mount the head, leave jog mode, use the arrows to aim and press **F** to fire. In O use the mouse and left button. [Rendering](../web/arena.js) rotates the mounted CAD head in yaw. The camera and muzzle effects follow both axes. The exported head is one mesh without a separate pitch bearing.

| Mounted workspace and M panel | Operator view in free practice |
|---|---|
| [![Workspace, head latch and launcher telemetry](screenshots/heavy/heavy-workspace.png)](screenshots/heavy/heavy-workspace.png) | [![Mounted Heavy with 200 practice rounds](screenshots/heavy/heavy-operator.png)](screenshots/heavy/heavy-operator.png) |

## CAD findings

The SolidWorks 2026 AP214 export calls the root **底盘放大版** (p290). It contains the wheel assemblies, chassis, a real articulated arm through J7, a gripper and a complete upper assembly. The export gives a single pose. It supplies no detachable constraint, alternate stow pose or transfer sequence. Product IDs here are zero-based indices in STEP product order.

- Source SHA-256 `f113d804a85603ed840d5b8810a852b2f3777479722aaac246d575d9d414951b`.
- The [inventory and mass ledger](../local-models/heavy-budget.json) covers 2,740,373 STEP entities, 338 products (53 assemblies and 285 unique parts), 680 occurrences including the root, and 607 leaf instances. Each catalog entry has its source name, count and child IDs or part volume and tessellation count. The `instances` ledger maps mass contributions to occurrences and rigid groups.
- Source lengths are millimetres and angles are radians. The vehicle uses metres, +X forward (p225 front plate, p295 rear), +Y left and +Z up. With the deck axis p205 as the XY reference and the export's vertical datum, the transform is `(-z, -x, y) × 0.001 − (-1.25, 0.086034205, 0)`.
- In that frame the original pose spans **(−338.015, −298.395, −160.601) to (324.944, 311.000, 626.396) mm**. For this independent check, the six occurrences within 1 mm of an outer face (products 5, 80, 261 and 335) were transformed into vehicle coordinates and bounded with OpenCascade `BRepBndLib.AddOptimal`, with triangulations and shape tolerances disabled. The ledger records the original 2,743,260-triangle mesh bounds at 0.22 mm deflection, before simplification or levelling. The greatest mesh-to-B-rep extent difference was 0.064 mm.
- All 1,083 RGB declarations carry the same pale alloy finish. The builder preserves that finish on metal and adds dark composite, rubber, teal and gold accents for legibility. Team markings and numbers are per-seat overlays.

### Physical estimates

The STEP geometry does not determine the mass of purchased or hollow components. OpenCascade integrates positive, closed solids before mesh reduction. [The builder](../tools/build_heavy.py) assigns material densities in kg/m³ (steel 7,850, aluminium 2,700, carbon 1,550, polymer 1,120, composite 1,350) and explicit unit masses for motors, wheels, battery, electronics and other purchased assemblies. Purchased units are counted once per occurrence. Selected housings and surface-only units use box moments. Assembly overlaps are retained. Added lightweight hardware uses an effective 620 kg/m³. These are simulation estimates without scale or load-cell validation.

| Configuration | Mass (kg) | CoM (mm) | Inertia at CoM (kg·m²), xx, yy, zz, xy, xz, yz |
|---|---:|---|---|
| Original export | 22.68785 | −30.051, −10.348, 72.261 | 0.887101, 0.921086, 1.116566, −0.012218, 0.062647, 0.008000 |
| Levelled, augmented, stowed | 23.89042 | −54.285, 1.728, 137.656 | 1.654003, 1.344785, 1.452141, −0.058491, 0.137118, −0.080219 |

Added mass is 1.20257 kg including the bridge, collars, cradle and pickup lug. The moving head totals 5.25905 kg. [heavy-model.json](../local-models/heavy-model.json) gives all 18 groups' mass properties in their own frames. The ledger uses rotated tensors and the parallel-axis theorem. MuJoCo uses an isotropic spin inertia for each rolling contact proxy.

## Wheels, suspension and armor

The two p48/p283 wheel beams carry four p261 **hexroll麦轮** wheels with four p243 M3508 drives, pivot hardware and eight p331 85 mm dampers. One p80 toothed wheel is present at the left rear. The four axles are parallel to Y and have no steering forks. The measured radius is 76.99 mm with a nominal 41 mm width. The single repeated wheel definition does not specify distinct left and right roller constraint models. The simulation assumes an alternating 45° mecanum layout.

| Index | Corner | Export hub x, y, z (mm) | Roller angle | Spring preload (mm) |
|---|---|---|---:|---:|
| 0 | Front right | 248.005, −232.950, −21.651 | −45° | 5.932 |
| 1 | Front left | 215.858, 236.550, −83.696 | +45° | 6.248 |
| 2 | Rear left | −248.005, 232.950, −21.651 | −45° | 10.675 |
| 3 | Rear right | −215.858, −236.550, −83.696 | +45° | 10.941 |

The export shows opposite diagonal travel. For four-point support, carriers and wheels move by ±31.023 mm to the mean hub height −52.673 mm. The ground plane is at −129.663 mm. The fixed belly clears it by 54.50 mm. Each guided beam is approximated by a vertical slide (−18 to +22 mm), 5,600 N/m and 175 N·s/m. Spring offsets balance weight, pitch and roll after subtracting unsprung loads. After 1,000 stationary steps on the flat UL3 mixed grid, the largest absolute slide offset across both stowed Heavy vehicles was 0.049 mm.

Each torque-limited spherical contact drives one diagonal direction and rolls freely on the transverse axis. For roller sign s, hub (x,y) and radius R, the actuator rate target is `(vx − s·vy + (−y − s·x)·ω)/(√2·R)`. Wheel speed error produces up to 3 N·m per actuator. Separate contact boxes represent rails, belly, side cases, electronics, collar, carriers and payload sections. Splitting the frame and head preserves open space for collision and lidar queries. The original single-box approximation caused a mixed-room corridor regression.

Four p335 AM02 plates measure 141 × 19 × 129.965 mm. Their outward normals tilt 15° upward. Front, right, rear and left centers in mm are (277.4, −4.5, 7.156), (4.5, −272.4, 45.156), (−267.4, 4.5, 7.156) and (−4.5, 272.4, 45.156). The same centers and orientations drive contact geometry, referee surfaces and team fiducials. Disabled seats extinguish their eight LEDs. The requested demo settings give actual Heavy seats 400 HP, 100 W and a 60 J buffer. These are simulator settings, without claiming rulebook certification.

## RM 2027 mechanical demonstration

**Extracted geometry.** The original J0–J2 base, bearings, plates and motors form `ArmBase` and `ArmLower`. The exported J3–J6 assemblies (p131, p315, p195 and p282) form a compound `ArmUpper` with the folded traverse straightened at its bearing. J7 (p253) drives `ArmWrist`. The p58 claw is separated into `Gripper`, `JawA` and `JawB`. The p272 云台改 upper assembly, p42 handle, p24/p149 covers and p102 computer move together as the detachable `DetachHead`.

**Added hardware and motion.** `HeadDock` combines the center collar, left stow cradle and support bridge above the rear shock. The bridge runs from the original J0 seat at (−190, −137) mm to the relocated shoulder at (−190, −210, 202.14) mm. A pickup lug on the head provides an outboard grasp point. The 190 and 410 mm effective links and joint limits are a fitted reduction of the original chain. The simulator adds a compensating tool yaw and two 13 mm jaw slides. Neither geometry nor timing establishes the physical motor torque required for this lift.

[heavy_arm.py](../arena/heavy_arm.py) solves the elbow-up inverse kinematics. Base yaw, shoulder, elbow and wrist orient the tool, and counter-rotation keeps the key aligned. Each Cartesian segment uses `10u³ − 15u⁴ + 6u⁵` for zero endpoint velocity and acceleration. The tool center is 96 mm below the wrist. While clamped, its offset from the head reference is fixed at (105, −207, 165) mm.

| Mount time | Motion | State |
|---|---|---|
| Before start | Head at (0, 170, 190) mm, arm parked | STOWED |
| 0–2.3 s | Reach above cradle, descend, close jaws | PICKING |
| 2.3–4.5 s | Lift to z = 282 mm and transfer to (0, 0) | LIFTING |
| 4.5–5.5 s | Lower to (0, 0, 128) mm and engage lock | DOCKING |
| 5.5–7.8 s | Open jaws, withdraw and park with the lock engaged | DOCKING → MOUNTED |
| Reverse, 7.8 s | Approach, grip, unlock, lift, return, release and park | DETACHING → STOWED |

Each driver controls only their seat. WebSocket messages take the form `{"type":"heavy_head","action":"mount"}` with `mount`, `detach` or `toggle`. Repeated inputs during transfer do not restart the sequence. The HUD reads `drive.arm.state`, `head_mounted`, `progress`, `joints`, `clamp` and `head_pose_local` (XYZ metres, fixed orientation in the chassis frame). Lock state changes at seating and unlocking, independently of the end of arm retraction. It does not trigger a referee workbench upgrade or change the configured power and HP.

The arm and payload carry mass in MuJoCo. Positions and rates are prescribed at 2 ms boundaries with bias compensation. Three chassis-relative slides constrain the payload. Grip, lock and release are kinematic. The simulation does not solve force closure, joint overload, slip or failure of the latch. The sweep test casts arm and head mesh edges against the frame, collar, payload and nearby rear-right wheel group at 79 poses 100 ms apart. It allows lug contact and flush seating. This sampled clearance check does not guarantee continuous collision avoidance, particularly against external objects around the moving arm.

## Offline EtherCAT controller migration

The [existing migration notes](ethercat.md) identify the crosstunnel-infantry input mapping at revision `828d42885556acfbd530a345ff9c9a01de331af1`. Heavy reuses the simulator's normalized WASD, Q/E and Shift conventions and [cycle.h](../profiles/control/ethercat/cycle.h). All timing is virtual. No SOEM, network or device interface is involved.

| Source | Heavy implementation |
|---|---|
| Upstream keyboard input → `ethercat.cpp` | [heavy_ethercat.cpp](../profiles/control/heavy_ethercat.cpp) keeps the same `drive.h` v1 entry points and feedback units. |
| `RMClock`, `RMSample`, `RMCycle` | [HeavyEthercatController](../arena/heavy.py) keeps a separate sequence, tick count, microsecond remainder, previous command and status per seat. |
| `rm_offline_advance` | A 40 ms browser call advances 20 cycles with the same observation. A partial tick holds, brake clears immediately, and invalid inputs, sequence errors, samples older than 120 ms or invalid elapsed time clear motion. |
| `mobility` | Normal/boost limits are 0.8/1.6 m/s and 1.1/2.2 rad/s. Planar vector slew is 2.4 m/s² and turn slew is 4.8 rad/s². Feedback subtracts 20% of overspeed without reversing the request. |
| Physical output | The four wheel loops use the measured asymmetric lever arms. Brake increases speed-error gain from 0.24 to 0.36. `velocity_cmd=True` accepts a pre-ramped SI command with physical clamping. `set_vehicle` rescales mass and inertia proportionally and updates springs, damping, preloads and torque limits for that seat. |

The package contains the [vehicle settings](../profiles/heavy-ethercat.json) and a zero-import Wasm module with `abi`, `step`, `forward`, `left`, `ccw`, `ecsim_status` and `ecsim_ticks`. The browser Worker sends SI targets directly to Heavy, CrossTunnel and Sentry. Heavy limits target speed and acceleration at each physics step. The legacy pre-ramped input remains available. See the [live flash guide](../deploy/vscode/README.md#直接刷写-8765-比赛房) for the seat 2 command.

## Rendering and inspection

The [binary model](../local-models/heavy.glb) has 18 independently positioned nodes, one indexed primitive per node, 157,448 triangles and 2,131,716 bytes. SHA-256 is `ec90035fd46f9557d361f36b5caa7a7384fcae60c7db6a5e2a42cc5e1a939922`. Shared WebGL buffers give full, mid and lite costs of 64,714, 31,286 and 12,439 triangles. One full and five lite Heavy vehicles fit the 129,000-triangle vehicle budget. Suspension, wheel spin, jaw travel, joints and head position interpolate between frames. Changing lineup releases the shared geometry and shadow resources. If either the GLB or model JSON is absent at startup, the legacy [box profile](../profiles/heavy.json) remains available.

The same UL1 Chrome view shows the cradle, lift and locked positions. Click an image to inspect the full 1536 × 960 capture.

| Stowed | Transferring | Locked |
|---|---|---|
| [![Stowed with the arm parked](screenshots/heavy/heavy-stowed.png)](screenshots/heavy/heavy-stowed.png) | [![Head lifted clear of the collar](screenshots/heavy/heavy-assembling.png)](screenshots/heavy/heavy-assembling.png) | [![Head centered and arm parked](screenshots/heavy/heavy-mounted.png)](screenshots/heavy/heavy-mounted.png) |

## Rebuild and verify

Run from the isolated worktree with the original file outside Git. The converter checks its digest and topology before using the product mappings. The runtime environment stays separate from OCP and Zig.

```sh
TMP_BUILD="$(mktemp -d)"
uv venv --python 3.12 "$TMP_BUILD/cad"
CAD_PY="$TMP_BUILD/cad/bin/python"
uv pip install --python "$CAD_PY" cadquery-ocp-novtk==7.9.3.1.1 \
  numpy==2.5.5 fast-simplification==0.1.13 meshoptimizer==0.2.30a0 ziglang==0.17.1
"$CAD_PY" -m tools.build_heavy /path/to/heavy.STEP --dest "$TMP_BUILD/out"
for part in heavy.glb heavy-model.json heavy-budget.json; do
  cmp "local-models/$part" "$TMP_BUILD/out/$part" || exit 1
done
export RM_ZIG_PYTHON="$CAD_PY"
PY=.venv-Darwin/bin/python
"$PY" -m tools.build_drive profiles/control/heavy_ethercat.cpp \
  --vehicle profiles/heavy-ethercat.json --output "$TMP_BUILD/heavy-ethercat.rmcar.json"
cmp profiles/heavy-ethercat.rmcar.json "$TMP_BUILD/heavy-ethercat.rmcar.json"
"$PY" tools/rmsim_cli.py check profiles/heavy-ethercat.rmcar.json
```

For the full suite, supply the pinned UC scene cache, the adjacent reference repositories under `RM_REFERENCE_ROOT`, Chrome and Node with Playwright available. Set `NODE` to the Node executable. The live UI runner creates disposable loopback listeners on port 0 and runs `"$NODE" --test tests/*.mjs` with their URLs. The Heavy fixture uses its own temporary UL1 room.

```sh
export PYTHONPATH="$PWD" OPERATOR_PYTHON="$PWD/.venv-Darwin/bin/python"
"$PY" -m unittest discover -s tests -p "test_*.py"
"$PY" tools/check_live_ui.py
# Optional recapture
HEAVY_SCREENSHOTS=1 "$NODE" --test tests/test_heavy_ui.mjs
```

### Verification results

- Independent rebuilds reproduced the GLB, both JSON files and the controller package byte for byte.
- The CLI checked 128 drive combinations and their brake cases. All error counters were zero. The Wasm module has no host imports. In the cross-runtime test, 2,000 variable-time inputs generated 39,039 matching ticks with identical statuses. The largest absolute output difference was 4.43 × 10⁻⁶.
- [Physics and CAD tests](../tests/test_heavy_cad_and_arm.py) exercise the GLB digest and nodes, mass and inertia checks, settled suspension, translation, turn, braking, both 3,900-step transfers, rigid grip offset, warning counters, sweep clearance, seat isolation and referee behavior. A separate startup check simulated an absent GLB and exercised both standalone and mixed fallback carts.
- [Live Chrome tests](../tests/test_heavy_ui.mjs) use real WebSocket frames to check mount, lock, detach and exact return to stow, then load the packaged controller through the local vehicle menu and check boosted SI commands. The mounted views also check the independent referee lock in match mode and the unlocked practice module. The Heavy run reported zero console or page errors.
- In a separate six-car UL3 practice check, seats 2 and 5 mounted together, responded on both axes and returned to STOWED. Blocked commands before mounting and after detachment left each seat at 200 rounds. MuJoCo reported no warnings.
- [Launcher regression](../tests/test_heavy_42mm_launcher.py) checks inhibited commands before mounting, two-axis response, a measured 42 mm hit, ammunition, heat and the restored interlock after detaching.
- The full macOS run passed **399/399 Python tests** and **39/39 Node and live Chrome tests** with zero skips, including the unchanged Odin1 isolation and RGB zero-truth audits.
