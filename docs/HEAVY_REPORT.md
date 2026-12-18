# Heavy in UL3 mixed rooms

Select **红方 03** or **蓝方 03** (zero-based seats 2 and 5). Press **H** at spawn and keep the chassis beside the workbench. Once the HUD says **已锁紧装头**, press **J** in a match, then **F**. In free training, skip the exchange. In the **O** operator view the first left click both requests pointer lock and starts the launcher.

| Before pickup | After latching and firing |
|---|---|
| [![CAD chassis and detached head resting on the original red workbench](screenshots/heavy/heavy-stowed.png)](screenshots/heavy/heavy-stowed.png) | [![42 mm projectile in flight](screenshots/heavy/heavy-firing.png)](screenshots/heavy/heavy-firing.png) |

## Assembly Zone

[The field](../arena/terrain.py) already contains the 0.403 m high chamfered corner workbenches. The red top spans X −6 to −5.25 and Y 3.55 to 4 m. Blue is rotated by π about the field origin. The head base sits inside that footprint. Its barrel faces into the supply zone. The original Sentry and infantry spawn lanes stay open.

| Team | Bench | Head origin in world metres | Chassis spawn XY | Heading |
|---|---|---|---|---|
| Red | `red_corner` | (−5.43, 3.74, 0.403) | (−4.89, 3.52) | +X |
| Blue | `blue_corner` | (5.43, −3.74, 0.403) | (4.89, −3.52) | −X |

Each side has one bench. Additional Heavies on custom rosters, UL1, UC and custom grids use floor staging at the rear left of their own starting pose. The UC floor follows the field bank. The module has a separate MuJoCo free root. The simulator fixes that root at the support pose until the jaws close, transfers the load via the grasp constraint, then engages the chassis latch. Moving or turning the chassis leaves an unclaimed head fixed in the world. Three.js compensates for interpolated vehicle motion between snapshots.

[The arm](../arena/heavy_arm.py) uses an elbow-up solution with a compensating swivel around the magazine. It approaches the existing p84 rubber rim from the side, lifts above the crossing, lowers onto the p44/p287 bearing at (0, 0, 0.05813981443) m and withdraws. **H** takes 21 seconds at 500 Hz. Capture occurs at 10.3 seconds and latching at 19 seconds. The reverse sequence returns the module to its original support. A distant request leaves ownership unchanged. Return to the same position and heading to re-engage. See [VR and keyboard controls](heavy-vr-arm-report.md).

[Pickup](screenshots/heavy/heavy-assembling.png) · [Mounted](screenshots/heavy/heavy-mounted.png) · [Workspace](screenshots/heavy/heavy-workspace.png) · [Operator HUD](screenshots/heavy/heavy-operator.png)

## 42 mm module and interlocks

Previously a zero-speed, zero-heat seat override survived launcher integration, and the physical latch never notified the match referee. [World](../arena/world.py) now initializes a formal UL3 Heavy with the [RMUL Heavy profile](../arena/rmul.py). A physical latch transition at the workbench synchronizes `installed` in that same physics step. The armed profile has a 450 HP cap, 250 heat, 66/s cooling, 16.5 m/s speed limit and 50 W drive limit. Supply healing still governs current HP. Detaching restores the module lock. Speed, heat, life state and ammunition checks remain independent.

* Formal UL3 starts with 100 HP, no rounds and 200 team gold. **J** spends 10 gold for one large round at an active friendly supply zone, including in operator view. Latching grants no ammunition.
* Free training starts with 200 rounds and uses the [training profile](../local-models/heavy-shooter.json). Both modes inhibit the feed and turret while unlatched.
* A short trigger request survives friction-wheel spin-up until the first debit or timeout. The wheels target 4,900 rpm. Release requires 4,890 rpm. The projectile is 42.5 mm in diameter and weighs 44.5 g. Measured speed is about 15.37 m/s. Each shot adds 100 heat and an effective armor hit deals 200 base damage.
* The mounted renderer separates the yaw frame from the moving pitch assembly at the exported index boundary. The p19/p173 shaft and p162 bore define the pitch pivot and the bore offset. Unmounted operator and RGB cameras use the chassis. Mounted views use the turret.

## CAD findings

The SolidWorks 2026 AP214 export calls the root **底盘放大版** (p290). It contains the wheel assemblies, chassis, a real articulated arm through J7, a gripper and a complete upper assembly. The export gives a single pose. It supplies no detachable constraint, alternate stow pose or transfer sequence. Product IDs here are zero-based indices in STEP product order.

- Source SHA-256 `f113d804a85603ed840d5b8810a852b2f3777479722aaac246d575d9d414951b`.
- The [inventory and mass ledger](../local-models/heavy-budget.json) covers 2,740,373 STEP entities, 338 products (53 assemblies and 285 unique parts), 680 occurrences including the root, and 607 leaf instances. Each catalog entry has its source name, count and child IDs or part volume and tessellation count. The `instances` ledger maps mass contributions to occurrences and rigid groups.
- Source lengths are millimetres and angles are radians. The vehicle uses metres, +X forward (p225 front plate, p295 rear), +Y left and +Z up. With the deck axis p205 as the XY reference and the export's vertical datum, the transform is `(-z, -x, y) × 0.001 − (-1.25, 0.086034205, 0)`.
- In that frame the original pose spans **(−338.015, −298.395, −160.601) to (324.944, 311.000, 626.396) mm**. For this independent check, the six occurrences within 1 mm of an outer face (products 5, 80, 261 and 335) were transformed into vehicle coordinates and bounded with OpenCascade `BRepBndLib.AddOptimal`, with triangulations and shape tolerances disabled. The ledger records the original 2,743,260-triangle mesh bounds at 0.22 mm deflection, before simplification or levelling. The greatest mesh-to-B-rep extent difference was 0.064 mm.
- All 1,083 RGB declarations carry the same pale alloy finish. The builder preserves that finish on metal and adds dark composite, rubber, teal and gold accents for legibility. Team markings and numbers are per-seat overlays.

### Physical estimates

The STEP geometry does not determine the mass of purchased or hollow components. OpenCascade integrates positive, closed solids before mesh reduction. [The builder](../tools/build_heavy.py) assigns material densities in kg/m³ (steel 7,850, aluminium 2,700, carbon 1,550, polymer 1,120, composite 1,350) and explicit unit masses for motors, wheels, battery, electronics and other purchased assemblies. Purchased units are counted once per occurrence. Selected housings and surface-only units use box moments. Assembly overlaps are retained. These are simulation estimates without scale or load-cell validation.

| Configuration | Mass (kg) | CoM (mm) | Inertia at CoM (kg·m²), xx, yy, zz, xy, xz, yz |
|---|---:|---|---|
| Original export | 22.68785 | −30.051, −10.348, 72.261 | 0.887101, 0.921086, 1.116566, −0.012218, 0.062647, 0.008000 |
| Levelled, arm parked, head latched | 22.68785 | −56.701, −31.937, 90.714 | 1.061316, 0.967112, 1.221619, −0.042839, 0.093484, 0.104548 |

The [GLB](../local-models/heavy.glb) contains 155,676 reduced STEP triangles in 17 groups. Every mesh comes from a CAD occurrence. Added mass is **0.0 kg**. There is no HeadDock group, second stand, arm bridge or pickup lug. The unladen chassis is 17.701199 kg and the head is 4.986649 kg. The [local group properties](../local-models/heavy-model.json) use rotated tensors and the parallel-axis theorem. The articulated gimbal and launcher masses and first moments are deducted from the head. The four wheel spin proxies carry their original mass with the eccentric first moment assigned to the corresponding carrier.

The STEP supplies one pose. Joint frames, the straightened compound J4 link, joint stops, collision hulls, grip, brake and reversible route are simulator fits. The two compensating rotations use the existing link meshes. The support and gripper constraints prescribe the transfer. The simulation does not predict rubber slip or real gripper load capacity.

## Wheels, suspension and armor

The two p48/p283 wheel beams carry four p261 **hexroll麦轮** wheels with four p243 M3508 drives, pivot hardware and eight p331 85 mm dampers. One p80 toothed wheel is present at the left rear. The four axles are parallel to Y and have no steering forks. The measured radius is 76.99 mm with a nominal 41 mm width. The single repeated wheel definition does not specify distinct left and right roller constraint models. The simulation assumes an alternating 45° mecanum layout.

| Index | Corner | Export hub x, y, z (mm) | Roller angle | Spring preload (mm) |
|---|---|---|---:|---:|
| 0 | Front right | 248.005, −232.950, −21.651 | −45° | 5.160 |
| 1 | Front left | 215.858, 236.550, −83.696 | +45° | 2.639 |
| 2 | Rear left | −248.005, 232.950, −21.651 | −45° | 6.025 |
| 3 | Rear right | −215.858, −236.550, −83.696 | +45° | 9.129 |

The export shows opposite diagonal travel. For four-point support, carriers and wheels move by ±31.023 mm to the mean hub height −52.673 mm. The ground plane is at −129.663 mm. The fixed belly clears it by 54.50 mm. Each guided beam is approximated by a vertical slide (−18 to +22 mm), 5,600 N/m and 175 N·s/m. The spring preloads exclude the head while it rests on the workbench. They also exclude unsprung loads.

Each torque-limited spherical contact drives one diagonal direction and rolls freely on the transverse axis. For roller sign s, hub (x,y) and radius R, the actuator rate target is `(vx − s·vy + (−y − s·x)·ω)/(√2·R)`. Wheel speed error produces up to 3 N·m per actuator. Separate contact boxes represent rails, belly, side cases, electronics, carriers and payload sections. Splitting the frame and head preserves open space for collision and lidar queries. The original single-box approximation caused a mixed-room corridor regression.

Four p335 AM02 plates measure 141 × 19 × 129.965 mm. Their outward normals tilt 15° upward. Front, right, rear and left centers in mm are (277.4, −4.5, 7.156), (4.5, −272.4, 45.156), (−267.4, 4.5, 7.156) and (−4.5, 272.4, 45.156). The same centers and orientations drive contact geometry, referee surfaces and team fiducials. Disabled seats extinguish their eight LEDs. The training profile uses 400 HP, 100 W and a 60 J buffer.

## Offline EtherCAT controller migration

The [existing migration notes](ethercat.md) identify the crosstunnel-infantry input mapping at revision `828d42885556acfbd530a345ff9c9a01de331af1`. Heavy reuses the simulator's normalized WASD, Q/E and Shift conventions and [cycle.h](../profiles/control/ethercat/cycle.h). All timing is virtual. No SOEM, network or device interface is involved.

| Source | Heavy implementation |
|---|---|
| Upstream keyboard input → `ethercat.cpp` | [heavy_ethercat.cpp](../profiles/control/heavy_ethercat.cpp) keeps the same `drive.h` v1 entry points and feedback units. |
| `RMClock`, `RMSample`, `RMCycle` | [HeavyEthercatController](../arena/heavy.py) keeps a separate sequence, tick count, microsecond remainder, previous command and status per seat. |
| `rm_offline_advance` | A 40 ms browser call advances 20 cycles with the same observation. A partial tick holds, brake clears immediately, and invalid inputs, sequence errors, samples older than 120 ms or invalid elapsed time clear motion. |
| `mobility` | Normal/boost limits are 0.8/1.6 m/s and 1.1/2.2 rad/s. Planar vector slew is 2.4 m/s² and turn slew is 4.8 rad/s². Feedback subtracts 20% of overspeed without reversing the request. |
| Physical output | The four wheel loops use the measured asymmetric lever arms. Brake increases speed-error gain from 0.32 to 0.36. `velocity_cmd=True` accepts a pre-ramped SI command with physical clamping. `set_vehicle` rescales mass and inertia proportionally and updates springs, damping, preloads and torque limits for that seat. |

The package contains the [vehicle settings](../profiles/heavy-ethercat.json) and a zero-import Wasm module with `abi`, `step`, `forward`, `left`, `ccw`, `ecsim_status` and `ecsim_ticks`. The browser Worker sends SI targets directly to Heavy, CrossTunnel and Sentry. Heavy limits target speed and acceleration at each physics step. The legacy pre-ramped input remains available. See the [live flash guide](../deploy/vscode/README.md#直接刷写-8765-比赛房) for the seat 2 command.

## Rebuild and verify

Run from the isolated worktree with the original file outside Git. The converter checks its digest and topology before using the product mappings. The runtime environment stays separate from OCP and Zig.

```sh
TMP_BUILD="$(mktemp -d)"
uv venv --python 3.12 "$TMP_BUILD/cad"
CAD_PY="$TMP_BUILD/cad/bin/python"
uv pip install --python "$CAD_PY" cadquery-ocp-novtk==7.9.3.1.1 \
  numpy==2.5.5 fast-simplification==0.1.13 meshoptimizer==0.2.30a0 ziglang==0.17.1
"$CAD_PY" -m tools.build_heavy /path/to/heavy.STEP --dest "$TMP_BUILD/out"
for part in heavy.glb heavy-model.json heavy-budget.json heavy-head-geometry.json; do
  cmp "local-models/$part" "$TMP_BUILD/out/$part" || exit 1
done
export RM_ZIG_PYTHON="$CAD_PY"
PY=.venv-Darwin/bin/python
"$PY" -m tools.build_drive profiles/control/heavy_ethercat.cpp \
  --vehicle profiles/heavy-ethercat.json --output "$TMP_BUILD/heavy-ethercat.rmcar.json"
cmp profiles/heavy-ethercat.rmcar.json "$TMP_BUILD/heavy-ethercat.rmcar.json"
"$PY" tools/rmsim_cli.py check profiles/heavy-ethercat.rmcar.json
```

For the full suite, supply the pinned UC scene cache, the adjacent reference repositories under `RM_REFERENCE_ROOT`, Chrome and Node with Playwright available. Set `NODE` to the Node executable. The live UI runner creates disposable loopback listeners on port 0 and runs `"$NODE" --test tests/*.mjs` with their URLs. The Heavy fixture uses its own temporary UL3 mixed room.

```sh
export PYTHONPATH="$PWD" OPERATOR_PYTHON="$PWD/.venv-Darwin/bin/python"
"$PY" -m unittest discover -s tests -p "test_*.py" -v
"$PY" tools/check_live_ui.py
# Optional recapture
HEAVY_SCREENSHOTS=1 "$NODE" --test tests/test_heavy_ui.mjs
```

### Verification results

* A fresh conversion of the pinned STEP reproduced the GLB and all three JSON files byte for byte. GLB SHA-256 is `e77c8b27a3c9de667a4e492b58e33644b2eb7fbc8a2bfce35a864a6809812b02`.
* [Workbench tests](../tests/test_heavy_workbench.py) check both stationary world anchors during driving, return and capture, distant rejection, VR latching, the combined center of mass, both ammunition ledgers and physical hits on a Sentry.
* [Chrome tests](../tests/test_heavy_ui.mjs) exercise a real UL3 mixed room over WebSocket, with no fabricated referee state. The firing image captures the rendered WebGL frame during flight. The other images include the browser HUD.
* [Arm tests](../tests/test_heavy_vr_arm.py) check the calibrated packet path, tracking loss, hard stops, workspace, collisions and seat permissions. These are simulator checks. No physical tracker or robot is required.
