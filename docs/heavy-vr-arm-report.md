# Heavy VR arm and head interface

[The VR bridge](../tools/vr_heavy_bridge.py) and [arm controller](../arena/heavy_vr.py) share the automatic transfer's latch with the simulated 42 mm launcher and two-axis turret. This link controls the simulator only.

## Operator controls

Select a CAD Heavy seat. In the default UL3 mixed lineup the zero-based Heavy seats are 2 and 5. Open **M** to see link state, the measured tool centre in vehicle FLU metres, all five joint angles, jaw state and latch status. **O** shows the latch, VR link, clamp reason, ammunition, heat and module state in the operator HUD. Leave O before using **L** or **I**. **I** toggles the current operating volume. The sphere marks the projected command, amber for a clamp. The ring at the dock pickup point turns green within 6 mm.

| Input | Result |
|---|---|
| **L** | Enter or leave keyboard indexing. Entry shows the wireframe. |
| **↑ / ↓**, **← / →**, **PgUp / PgDn** | Jog forward/back, left/right and up/down. |
| **1**, **2** | Place the virtual hand target at the cradle or dock pickup point. Wait for the actual tool to arrive. |
| **Enter** | Toggle the jaws. Close at pickup, then open at the destination. |
| **H** | Use the reversible automatic sequence. If already carrying, finish the transfer away from the pickup seat. |

For a manual round trip, press **L**, then **1**. Wait for XYZ to reach (0.105, −0.037, 0.355). Close with **Enter**, wait for 夹持中, then press **2**. Open when 已对准 appears. The lock engages before the jaws open. Reverse the steps to stow. An open command in transit leaves the load secured. Close and open again at the seat. Losing tracking or releasing the clutch retains the payload. The existing 7.8 s automatic path still starts from either parked state.

## Input contract

Use the existing room URL and key. The bridge claims a free seat through the normal WS seat request and waits for the server to report its driver ID. It cannot share an occupied seat. A browser driving that seat can send the same messages on its own socket. The server checks the current seat, vehicle, life state, simulation mode and server-wide `profile:heavy` debug lease on the simulation thread. The first VR command acquires the lease and subsequent commands renew it. An existing lease held by another debugger blocks VR control.

* WS uses `/ws?room=ROOM&key=KEY` and `type=vr_arm`. The size ceiling is 8 KiB for VR. Original non-VR messages retain their 2 KiB limit.
* HTTP uses `POST /api/vr-arm?room=ROOM&key=KEY`, JSON and the live WS hello's `id` and `debugToken` in `X-Debugger-Id` and `X-Debugger-Token`. HTTP success acknowledges dispatch. Check `drive.arm` for motion and tracking state. Disconnecting invalidates the WS token.
* The standard stream is `embodied.teleop_target/v1`, either flat or in a `{received_unix, topic, data}` recorder envelope. It carries `position` in calibrated right/forward/up metres, `rotation` as a 3×3 matrix, `gripper` (−1 open, +1 closed), `gate_open`, sequence, timing, tracking and calibration metadata. The bridge skips interleaved status records. The October capture has 4,293 targets and 28 status messages. Replay rebases clock fields while preserving source timing and position, rotation and grip values.
* The virtual gripper exposes HTTP `/api/state` with `following`, `gate_open`, `count`, `receive_age_ms`, position, rotation and gripper. Its position already includes the mapper scale. Raw hub input uses the calibrated position directly. For either source, relative FLU translation is (Δforward, −Δright, Δup) added to the current tool anchor. The five fitted axes maintain a level, keyed load. Hand rotation is validated when supplied and does not rotate that load.
* Send fresh samples regularly, preferably at 50–90 Hz. For a local publisher, monotonic receive times share the simulation clock. Across hosts, supply source-side `receive_age_ms` and synchronize wall clocks for Unix timestamps. The ZMQ adapter measures age on the tracker host. A paused sample may retain an old pose. Repeated sequence numbers do not refresh the watchdog.
* A rising clutch anchors the hand to the tool's stopping point. Release discards the anchor. Bad tracking, an all-zero raw Quest position, an invalid matrix or calibration change inhibits following. The missing-stream watchdog stops advancing the reference after 70 ms so its 80 ms smoothing window drains by 150 ms. Recovery requires release and a fresh engagement. Send `{"type":"vr_arm","enabled":false}` to exit. Taking over during H slows the transfer clock to rest over 40 ms. On return, the controller rejoins the original path at rest.
* Telemetry under `drive.arm` includes `ee_m`, `target_m`, `workspace_mode`, `workspace_clamped`, `clamp_reason`, `dock_aligned`, `holding_head`, `gripper_closed`, `head_mounted`, `head_pose_local`, `joints` and `vr.{connected,clutch,tracking_lost}`. The legacy `progress` field describes the automatic clock.

A minimal calibrated browser sequence is shown below. Repeat the engaged samples while following. Supply a new hand anchor after repositioning.

```jsonl
{"type":"vr_arm","clutch":false}
{"type":"vr_arm","position":[0.1,0.2,0.3],"clutch":true,"tracking_valid":true,"trigger":false}
{"type":"vr_arm","position":[0.1,0.25,0.3],"clutch":true,"tracking_valid":true,"trigger":false}
{"type":"vr_arm","clutch":false}
```

The bridge reads `RM_ROOM_KEY` from the environment. Choose one source and optionally add `--http` for authenticated POST delivery. These examples assume a disposable simulator at the URL supplied in `SIM`.

```sh
PY=.venv-Darwin/bin/python
VR=/Users/jin/Documents/ChatGPT/VR
"$PY" tools/vr_heavy_bridge.py --url "$SIM" --room default --seat 2 \
  --replay "$VR/stage2-repo-20261001/target-stream-154057.jsonl"
"$PY" tools/vr_heavy_bridge.py --url "$SIM" --seat 2 --http --mapper http://127.0.0.1:8767/api/state
"$PY" tools/vr_heavy_bridge.py --url "$SIM" --seat 2 --zmq tcp://127.0.0.1:8130
```

Only `--zmq` requires optional `pyzmq`. It subscribes to multipart topic `teleop_target`. Generic upstream JSON sources can use `--udp PORT` on loopback or `--ws URL`. The October gripper server itself serves HTTP and subscribes to ZMQ. No tracker startup or calibration writes are needed for replay.

## Geometry and limits

The [CAD report](HEAVY_REPORT.md) describes the reduction from the single STEP pose. The simulator's fitted stops are in [heavy-model.json](../local-models/heavy-model.json). Its `arm.workspace` is also returned by `heavy.info()`. The origin is the export's vehicle datum, with +X forward, +Y left and +Z up. Ground is at −0.129663485 m. The tool is 0.096 m below the wrist. The pickup offset from either head origin is (0.105, −0.207, 0.165) m.

| Joint | Parent-local pivot (m) | Axis | Hard interval (rad) |
|---|---|---|---|
| Base yaw | (−0.190, −0.210, 0.20214) | +Z | [−1, 1] |
| Shoulder | (0, 0, 0) | −Y | [0.1, 2.8] |
| Elbow | (0.190, 0, 0) | −Y | [−2.7, −0.1] |
| Wrist | (0.410, 0, 0) | −Y | [−1.8, 1.8] |
| Tool yaw | (0, 0, 0) | +Z | [−1, 1] |

The operating envelope has **horizontal shoulder radius 0.272–0.457083 m**, **vehicle Z 0.158–0.460 m** and **azimuth −0.705568 to +0.566491 rad**. These extrema summarize a union of convex cells. Testing each interval separately would admit unsafe combinations.

* For stow and dock the empty tool can use an outboard box, a rising prism and the occupied seat's vertical cone. The mounted box starts at X 0.120 and ends at Y −0.310 to clear the head. The stowed box starts at X 0.080 and ends at Y −0.270. Both extend to X 0.205 and Y −0.440. Each prism's lower face follows the park-to-overhead line in YZ.
* With a load, the cones join a transfer box at Z 0.447. The head base is then 0.282 m high. Each cone permits at most 0.04 m of lateral offset per metre above the seat. The level tool preserves orientation. The 6 mm capture check uses actual 3D distance. A final centring move brings the lug to the exact seat before changing load ownership.
* The lowest permitted jaw point is at least 0.135 m, above the deck and side cases (0.121), armor (0.111), wheels and carriers at full bump (0.095) and the 0.030 m vehicle-Z floor margin. The taller light starts at Y 0.167, clear of the gripper. The two 79 mm radius seats have centres 170 mm apart. A carried load stays in the approach cones below transfer height.
* The solver projects into every cell and chooses the least Euclidean distance. Box projection clips components. Prism projection reduces to the sloping edge in YZ when needed. Cone projection reduces to a capped wedge in radius and height. Motion changes cells only at shared points and drains the filter before leaving the old cell. This gives the nearest permitted target while keeping the route inside the union.

### Kinematic verification

Let `r = hypot(x+0.190,y+0.210)`, `h = z−0.10614`, `a = 0.190`, `b = 0.410` and `d = hypot(r,h)`. The elbow hard stops imply a **wrist distance** interval of [0.251685, 0.599351] m from `sqrt(a²+b²+2ab cos(elbow))`. Even the enclosing operating rectangle keeps d between 0.276 and 0.579 m. This avoids both elbow singularities and the yaw singularity. Analytic elbow-up IK uses `−acos((d²−a²−b²)/(2ab))`. The wrist cancels shoulder plus elbow and tool yaw cancels base yaw.

The interval test encloses the entire radial/height rectangle in 40 × 40 subrectangles. For each it bounds the monotone elbow angle, the shoulder triangle angle and the elevation angle at their respective extrema. Interval addition then bounds the wrist. The solver also checks all hard stops before returning a configuration.

The simulation selects 3 rad/s and 90 rad/s² per joint. VR limits the reference to 0.18 m/s and averages 40 samples at 500 Hz, bounding Cartesian acceleration by 2 × 0.18 / 0.080 = 4.5 m/s² even on reversal.

For the VR path, the elbow sine magnitude stays above 0.54 over the enclosing rectangle. The inverse planar Jacobian rows for absolute lower and upper link directions have norms bounded by `1/(0.54a)` and `1/(0.54b)`. At 0.18 m/s, their rates are below 1.755 and 0.814 rad/s. The relative elbow rate is below their sum. The acceleration bound for the planar wrist coordinates is `4.5 + 0.18²/0.272`. Adding `a × 1.755² + b × 0.814²` for link centripetal terms and multiplying by the sum of the two row bounds gives less than 79 rad/s². Yaw is below `0.18/0.272` rad/s, with acceleration below `(4.5 + 2 × 0.18²/0.272)/0.272` rad/s². Counter-rotations preserve these limits. Tests check finite differences of all five angles. The two jaws each travel 13 mm. These are simulation settings. The geometry checks include sampled triangle-edge intersections and do not certify continuous mesh clearance, external obstacles, force closure, motor capacity or physical stops.

## Head latch and 42 mm module

[HeavyCart](../arena/heavy.py) reads `head_mounted` from the actual dock state during VR control and the seating phase during H. A closed gripper, a target inside the dock cone or a transfer in progress cannot substitute for a latch. Until mounted, the turret targets centre and the launcher blocks feed and release. The interlock returns on unlatching. [World](../arena/world.py) routes each seat's commands and applies the referee limits independently.

The [module configuration](../local-models/heavy-shooter.json) specifies 100 match rounds of type `large` (42.5 mm, 44.5 g), a 16.5 m/s maximum, 200 HP per valid hit and +100 heat per shot. In RMUL 2027 UL3, zero initial allowance and a separate referee workbench lock still apply. For a firing check, use free practice with 200 rounds, mount the head, turn off L, aim with the arrows and press F. In O the mouse controls the turret.

[Head geometry](../local-models/heavy-head-geometry.json) records the neutral mounted transform. [The renderer](../web/arena.js) turns the single CAD head mesh in yaw and moves the virtual camera and muzzle with yaw and pitch. [Keyboard controls](../web/app.js), the [M panel](../web/vehicles.js) and [O HUD](../web/operator.js) use live seat data. Authenticated `/api/status` retains the numeric `cars` count and exposes `heavySeats["2"]` and `heavySeats["5"]` in the default mixed room. Each includes `arm.vr`, `arm.workspace_clamped`, `launcher.projectile_type`, ammunition and `gimbal.joints`. See the [mounted screenshots](HEAVY_REPORT.md#42-mm-module-and-interlocks).

## Verification

The full Python command is `.venv-Darwin/bin/python -m unittest discover -s tests -p "test_*.py"`. With the project on PYTHONPATH and NODE pointing to Node with Playwright available, `.venv-Darwin/bin/python tools/check_live_ui.py` starts disposable loopback rooms and invokes `"$NODE" --test tests/*.mjs`. The suite covers automatic transfer, the M panel and keyboard jog, Heavy WASM import, mixed-room live flash and asset disposal. The [arm tests](../tests/test_heavy_vr_arm.py) use the real JSONL when present and a schema-equivalent fixture elsewhere.

A separate 60 s WS bridge run in a keyed, disposable UL1 room completed without a tracking-loss event or room fault. Local synthetic sources exercised the mapper, UDP, WS and multipart ZMQ adapters. The ZMQ check used the Mac user installation of pyzmq, which is optional in the project virtual environment. A takeover sweep at every 13th tick of the 3,900-tick H path (301 starts, 220 steps each, seeded changing targets) measured a maximum of 1.806 rad/s and 46.742 rad/s² rounded up. No physical Quest or robot was used.

A Chrome keyboard run picked up the head, latched it, then returned it to the cradle. The capture shows the head above the stow seat during transfer. The cyan target is at the destination and the amber ring shows that the tool has yet to align.

[![Heavy keyboard VR transfer and telemetry](screenshots/heavy/heavy-vr.jpg)](screenshots/heavy/heavy-vr.jpg)

The macOS release check passed **399/399 Python tests** and **39/39 Node and live Chrome tests** with no skips. Chrome verified clamp feedback, both latch states, the independent match lock and the unlocked practice module.
