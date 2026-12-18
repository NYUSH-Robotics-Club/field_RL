# Heavy VR arm and head interface

[The VR bridge](../tools/vr_heavy_bridge.py) and [arm controller](../arena/heavy_vr.py) share the automatic transfer's latch with the simulated 42 mm launcher and two-axis turret. This link controls the simulator only.

## Operator controls

Select a CAD Heavy seat. In the default UL3 mixed lineup the zero-based Heavy seats are 2 and 5. Open **M** to see link state, the measured tool centre in vehicle FLU metres, all seven joint angles, jaw state and latch status. **O** shows the latch, VR link, clamp reason, ammunition, heat and module state in the operator HUD. Leave O before using **L** or **I**. **I** toggles the current operating volume. The sphere marks the projected command, amber for a clamp. The ring at the dock pickup point turns green within 6 mm.

| Input | Result |
|---|---|
| **L** | Enter or leave keyboard indexing. Entry shows the wireframe. |
| **↑ / ↓**, **← / →**, **PgUp / PgDn** | Jog forward/back, left/right and up/down. |
| **1**, **2** | Place the virtual hand target at the world pickup point or chassis mount. Wait for the actual tool to arrive. |
| **Enter** | Toggle the jaws. Close at pickup, then open at the destination. |
| **H** | Use the reversible automatic sequence. If already carrying, finish the transfer away from the pickup seat. |

In UL3, start beside your own workbench. Press **L**, then **1**. When the tool reaches `stow_tip`, press **Enter** and wait for **夹持中**. Press **2**, wait for **已对准**, then press **Enter** to latch. The server confirms the installation with the referee on the same step. Exit indexing with **L**. In a match press **J** to exchange 10 gold for one round. Press **F** or use the left mouse button in **O** to fire.

To return the head, drive back to the original workbench pose. Use **2**, close the jaws, use **1**, then open on the table. A release in transit retains the load. Re-engage and open again at the destination. The gripper stays closed on tracking loss while carrying. **H** can finish a partial transfer. A complete automatic stroke including withdrawal takes 21 seconds.

## Input contract

Use the existing room URL and key. The bridge claims a free seat through the normal WS seat request and waits for the server to report its driver ID. It cannot share an occupied seat. A browser driving that seat can send the same messages on its own socket. The server checks the current seat, vehicle, life state, simulation mode and server-wide `profile:heavy` debug lease on the simulation thread. The first VR command acquires the lease and subsequent commands renew it. An existing lease held by another debugger blocks VR control.

* WS uses `/ws?room=ROOM&key=KEY` and `type=vr_arm`. The size ceiling is 8 KiB for VR. Original non-VR messages retain their 2 KiB limit.
* HTTP uses `POST /api/vr-arm?room=ROOM&key=KEY`, JSON and the live WS hello's `id` and `debugToken` in `X-Debugger-Id` and `X-Debugger-Token`. HTTP success acknowledges dispatch. Check `drive.arm` for motion and tracking state. Disconnecting invalidates the WS token.
* The standard stream is `embodied.teleop_target/v1`, either flat or in a `{received_unix, topic, data}` recorder envelope. It carries `position` in calibrated right/forward/up metres, `rotation` as a 3×3 matrix, `gripper` (−1 open, +1 closed), `gate_open`, sequence, timing, tracking and calibration metadata. The bridge skips interleaved status records. Replay rebases clock fields while preserving source timing and position, rotation and grip values.
* The virtual gripper exposes HTTP `/api/state` with `following`, `gate_open`, `count`, `receive_age_ms`, position, rotation and gripper. Its position already includes the mapper scale. Raw hub input uses the calibrated position directly. For either source, relative FLU translation is (Δforward, −Δright, Δup) added to the current tool anchor. The fitted axes maintain a level, keyed load. Hand rotation is validated when supplied and does not rotate that load.
* Send fresh samples regularly, preferably at 50–90 Hz. For a local publisher, monotonic receive times share the simulation clock. Across hosts, supply source-side `receive_age_ms` and synchronize wall clocks for Unix timestamps. The ZMQ adapter measures age on the tracker host. A paused sample may retain an old pose. Repeated sequence numbers do not refresh the watchdog.
* A rising clutch anchors the hand to the tool's stopping point. Release discards the anchor. Bad tracking, an all-zero raw Quest position, an invalid matrix or calibration change inhibits following. The missing-stream watchdog stops advancing the reference after 70 ms so its 80 ms smoothing window drains by 150 ms. Recovery requires release and a fresh engagement. Send `{"type":"vr_arm","enabled":false}` to exit. Taking over during H slows the transfer clock to rest over 40 ms. On return, the controller rejoins the original path at rest.
* Telemetry under `drive.arm` includes `ee_m`, `target_m`, `workspace_mode`, `workspace_clamped`, `clamp_reason`, `dock_aligned`, `holding_head`, `gripper_closed`, `head_mounted`, `head_pose_local`, `head_world`, `stage_world`, `stage_quat`, `stage_local`, `stow_tip`, `dock_tip`, `at_stage`, `hint`, `joints` and `vr.{connected,clutch,tracking_lost}`. The legacy `progress` field describes the automatic clock.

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
"$PY" tools/vr_heavy_bridge.py --url "$SIM" --room default --seat 2 \
  --replay "$HEAVY_VR_CAPTURE"
"$PY" tools/vr_heavy_bridge.py --url "$SIM" --seat 2 --http --mapper http://127.0.0.1:8767/api/state
"$PY" tools/vr_heavy_bridge.py --url "$SIM" --seat 2 --zmq tcp://127.0.0.1:8130
```

Only `--zmq` requires optional `pyzmq`. It subscribes to multipart topic `teleop_target`. Generic upstream JSON sources can use `--udp PORT` on loopback or `--ws URL`. No tracker startup or calibration writes are needed for replay.

## Coupling loads

Press **M** to monitor the wrench transferred through the gripper during pickup and the dock after latching. Use `arm.stow_reference` for the indexed command and `arm.stow_tip` for the suspension-compensated endpoint. The 6 mm jaw window does not authorize latching. A failed pose or speed check retains gripper custody and reports `MISALIGNED`. See [装头连接结合部受力分析与实车结构建议](HEAVY_REPORT.md#装头连接结合部受力分析与实车结构建议) for the tighter seating limits, hole indexing assumption, peak loads and validation plan.

## Geometry and limits

The [CAD report](HEAVY_REPORT.md) lists the original components, fitted joints and workbench positions. Coordinates are metres in vehicle FLU, with +X forward, +Y left, +Z up. The ground datum is −0.129663485 m. The original frame supports the shoulder at (−0.190, −0.137, 0.10013981443). The 0.190 and 0.410 m links place the wrist 0.102 m inboard and 0.010 m above the tool centre.

| Reference | FLU coordinates in metres |
|---|---|
| Grip relative to head base, on the existing p84 rim | (0.105, −0.077, 0.238) |
| Workbench pickup at nominal UL3 spawn | (−0.435, 0.143, 0.50834) |
| Floor pickup on a level field | (−0.435, 0.143, 0.10834) |
| Mounted grip at the CAD bearing | (0.105, −0.077, 0.29614) |
| Parked grip | (0.082, −0.235, 0.210) |

The independent workbench pose is converted each step with `Rᵀ (p_stage − p_chassis)`. Pickup alignment uses the current suspension height. The nominal head position is 540 mm aft and 220 mm left of the vehicle origin. The acquisition window is 36 mm around this pose and about 1.62° of orientation error. The solver verifies reach and joint limits over the approach and transfer before accepting the stroke. **1** and **2** use the seat's own route. Avoid hardcoding the nominal table above into a VR client.

[The controller](../arena/heavy_arm.py) projects hand targets onto a small free-motion volume and connected approach, lift, crossing and descent segments. It uses the elbow-up branch and compensating rotations to keep the module level. The crossing tool height is 0.538 m. The motion reference is limited to 0.18 m/s with an 80 ms smoothing window. The jaw capture tolerance is 6 mm. The reference comes to rest at segment boundaries. Stop and loss-of-tracking commands drain the smoother before the 150 ms deadline.

[Keyboard clutch and CAD grip in Chrome](screenshots/heavy/heavy-vr.jpg)

![Workspace, measured joints and latch in Chrome](screenshots/heavy/heavy-workspace.png)

## Verification

[VR tests](../tests/test_heavy_vr_arm.py) exercise packet validation, stale tracking, clutch release, recalibration, handoff, the six-millimetre gate, inverse kinematics and reduced-mesh clearance. The default replay is a generated packet fixture. Set `HEAVY_VR_CAPTURE` explicitly for a compatible local recording. No private recording is required for the default suite.

[Workbench integration](../tests/test_heavy_workbench.py) covers Red and Blue on UL3, including VR packets through the physical latch and referee. [Chrome](../tests/test_heavy_ui.mjs) also sends keyboard indexing through the browser WebSocket. The checks exercise the simulator and protocol without starting real hardware.
