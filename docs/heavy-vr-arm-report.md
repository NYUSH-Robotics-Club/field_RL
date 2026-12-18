# Heavy VR arm and head interface

[The VR bridge](../tools/vr_heavy_bridge.py) and [arm controller](../arena/heavy_vr.py) share the automatic transfer's latch with the simulated 42 mm launcher and two-axis turret. This link controls the simulator only.

## Operator controls

Select a CAD Heavy seat. In the default UL3 mixed lineup the zero-based Heavy seats are 2 and 5. Open **M** to see link state, the measured tool centre in vehicle FLU metres, all seven joint angles, jaw state and latch status. **O** shows the latch, VR link, clamp reason, ammunition, heat and module state in the operator HUD. Leave O before using **L** or **I**. **I** toggles the current operating volume. The sphere marks the projected command, amber for a clamp. The ring at the dock pickup point turns green within 6 mm.

| Input | Result |
|---|---|
| **L** | Enter or leave keyboard indexing. Entry shows the wireframe. |
| **↑ / ↓**, **← / →**, **PgUp / PgDn** | Jog forward/back, left/right and up/down. |
| **[ / ]**, **, / .** | In L, lower/raise wrist pitch or yaw left/right. M shows the applied offsets in degrees. |
| **V** | Cycle follow, onboard, field and **腕部视角** for a Heavy driver or spectator. Other profiles keep three views. |
| **Shift+P** | In Heavy follow view, toggle the bottom-right **画中画** wrist inset in place of the map. P still pauses. |
| **1**, **2** | Place the virtual hand target at the world pickup point or chassis mount. Wait for the actual tool to arrive. |
| **0** | Retract the empty gripper to standby. Wait for it to stop before leaving indexing. |
| **Enter** | Toggle the jaws. Close at pickup, then open at the destination. |
| **H** | Use the reversible automatic sequence. If already carrying, finish the transfer away from the pickup seat. |

In UL3, start beside your own workbench. Press **L**, then **1**. When the tool reaches `stow_tip`, press **Enter** and wait for **夹持中**. Press **2**, wait for **已对准**, then press **Enter** to latch. The server confirms the installation with the referee on the same step. Press **0** to withdraw through the slot and return to standby, then **L**. An extended arm inhibits firing. In a match press **J** to exchange 10 gold for one round. Press **F** or use the left mouse button in **O** to fire.

To return the head, drive back to the original workbench pose. Use **2**, close the jaws, use **1**, then open on the table and press **0** to retract. A release in transit retains the load. Re-engage and open again at the destination. The gripper stays closed on tracking loss while carrying. **H** can finish a partial transfer. A complete automatic stroke including withdrawal takes 25 seconds.

## Input contract

Use the existing room URL and key. The bridge claims a free seat through the normal WS seat request and waits for the server to report its driver ID. It cannot share an occupied seat. A browser driving that seat can send the same messages on its own socket. The server checks the current seat, vehicle, life state, simulation mode and server-wide `profile:heavy` debug lease on the simulation thread. The first VR command acquires the lease and subsequent commands renew it. An existing lease held by another debugger blocks VR control.

* WS uses `/ws?room=ROOM&key=KEY` and `type=vr_arm`. The size ceiling is 8 KiB for VR. Original non-VR messages retain their 2 KiB limit.
* HTTP uses `POST /api/vr-arm?room=ROOM&key=KEY`, JSON and the live WS hello's `id` and `debugToken` in `X-Debugger-Id` and `X-Debugger-Token`. HTTP success acknowledges dispatch. Check `drive.arm` for motion and tracking state. Disconnecting invalidates the WS token.
* The standard stream is `embodied.teleop_target/v1`, either flat or in a `{received_unix, topic, data}` recorder envelope. It carries `position` in calibrated right/forward/up metres, `rotation` as a 3×3 matrix, `gripper` (−1 open, +1 closed), `gate_open`, sequence, timing, tracking and calibration metadata. The bridge skips interleaved status records. Replay rebases clock fields while preserving source timing and position, rotation and grip values.
* The virtual gripper exposes HTTP `/api/state` with `following`, `gate_open`, `count`, `receive_age_ms`, position, rotation and gripper. The bridge multiplies position by the gain before indexing. Relative FLU translation is (Δforward, −Δright, Δup) added to the current reference anchor. Legacy clients sending directly to the room retain their own scaling.
* The first valid rotation after clutch engagement anchors the hand. For the RFU-to-FLU basis change C, the relative matrix is `C @ (R_hand @ R_anchor.T) @ C.T`. Elevation of its forward column drives pitch. Twist about +Z from both horizontal axes drives yaw. The controller unwraps yaw and holds the last value at the upside-down singularity. Positive pitch raises the forward axis and positive yaw turns left. Sending no rotation requests the original level pose.
* Send fresh samples regularly, preferably at 50–90 Hz. For a local publisher, monotonic receive times share the simulation clock. Across hosts, supply source-side `receive_age_ms` and synchronize wall clocks for Unix timestamps. The ZMQ adapter measures age on the tracker host. A paused sample may retain an old pose. Repeated sequence numbers do not refresh the watchdog.
* A rising clutch anchors the hand to the tool's stopping point. Release discards the anchor. Bad tracking, an all-zero raw Quest position, an invalid matrix or calibration change inhibits following. The missing-stream watchdog stops advancing the reference after 90 ms so its 60 ms smoothing window drains by 150 ms. Recovery requires release and a fresh engagement. Send `{"type":"vr_arm","enabled":false}` to exit. Taking over during H slows the transfer clock to rest over 40 ms. On return, the controller rejoins the original path at rest.
* Telemetry under `drive.arm` includes `ee_m`, `reference_m`, `target_m`, `wrist_pitch_offset` and `tool_yaw_offset` (applied radians), `workspace_mode`, `workspace_clamped`, `clamp_reason`, `dock_aligned`, `holding_head`, `gripper_closed`, `head_mounted`, `head_pose_local`, `head_world`, `stage_world`, `stage_quat`, `stage_local`, `stow_tip`, `dock_tip`, `at_stage`, `hint`, `joints` and `vr.{connected,clutch,tracking_lost,orientation}`. The legacy `progress` field describes the automatic clock.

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

Prefer the local tracker hub. With no explicit source the bridge selects `--zmq tcp://127.0.0.1:8130` and needs optional `pyzmq`. It subscribes to multipart topic `teleop_target`. Generic upstream JSON sources can use `--udp PORT` on loopback or `--ws URL`. Replay requires no tracker.

* Direct and replay inputs default to 1×. Try `--gain 1.25` for a shorter reach. Mapper input defaults to 1/scale, assuming 0.3 if absent, so 30 mm of mapped motion gives a 100 mm request at the usual setting. An explicit gain replaces this multiplier. Use `--gain 1` to keep the mapper output unchanged. Keep mapper scale constant during a clutch.
* Verify that the mapper on port 8767 reports changing rotation matrices. If `orientation` is false, enable it in the mapper or choose direct ZMQ. The bridge leaves the matrix intact. Use `--mapper-clock` only with trustworthy `receive_age_ms` when the mapper clock differs. This option preserves the reported age, adds the HTTP round trip, then stamps the sample on the bridge clock. Synchronize bridge and simulator wall clocks.
* Transient input expiry and arm warnings are rate-limited in the log. A busy seat or network disconnect triggers a new WS hello and seat request with 0.25–5 s backoff. An interrupted replay stops to avoid repeating a transfer. After a real disconnect or watchdog hold, release and re-engage the clutch. Paused frames never supply a pose anchor. The 150 ms freshness and driver lease checks remain in force.

## Manual motion and clearance

The manual reference tops out at 0.40 m/s. It slows to 0.09 m/s within 50 mm of pickup to leave suspension compensation room. The controller estimates joint travel for each 2 ms reference step and reduces the step above 2.1 rad/s. A 60 ms moving average limits acceleration on reversals. The test suite measures the resulting joints against 3 rad/s and 90 rad/s². The automatic H timing is unchanged.

A 500 Hz reference-only sweep from the first to the last waypoint of each route in UL1 and UL3 reached 0.40 m/s. The largest joint speed and acceleration across these six nominal sweeps were 2.024 rad/s and 67.64 rad/s² rounded up. These measurements exclude physical suspension motion and simultaneous hand rotation. The VR tests separately check the simulated round trip, wrist and direction reversals.

`solve(arm, grip)` keeps the original level, keyed pose. With offsets, J6 rotates about the flange on that same curve. `reference_m` is the stopping reference and `ee_m` is the physical jaw centre, displaced by pitch on the 105.3 mm lever. Use the reference for relative commands. The 6 mm ring uses the actual TCP and nearest seat. Green indicates proximity. Finger closure, pose and velocity checks still govern ownership.

A retracted jaw can intersect the frame at −0.15 rad pitch in the reduced mesh. The park envelope therefore allows −0.025…+0.10 rad pitch and ±0.10 rad yaw. During the unloaded rise it expands to −0.10…+0.15 and ±0.28 rad respectively. Offsets slew at up to 1.1 rad/s before filtering. They taper to zero by 255 mm of reference travel from park, before the crossing and receiver. The low box away from park, automatic handoff, latch alignment and rigidly welded carry all use keyed orientation. Return to park and centre with **0** before exiting L. The [existing clearance survey](HEAVY_REPORT.md) and the frame proximity below leave little room for widening the transfer corridors.

## Eye-in-hand mount

Attach a short drop bracket to the aft face of the **rotating Gripper housing after J7**, above the finger pivots. Offset the lens 9 mm left of centre to clear the chassis at the inboard corner of the jog box. A centred lens left only 3.59 mm at one corner. The J6 and J7 origins coincide. In gripper-local FLU, +X follows the p42 bar toward the muzzle, +Y points left and +Z points up when level. An attachment upstream of J7 would lose tool yaw.

| Dimension | Recommended optical geometry |
|---|---|
| Lens centre relative to the common origin | **(−36, +9, −81) mm** |
| Lens centre relative to the grip TCP | **(−36, +9, +24.3) mm** |
| Aim and working distance | (0, 0, −105.3) mm, 44.36 mm from lens |
| Local pitch, yaw, roll | **−33.22°, −14.04°, 0°** |
| Rectified field of view | **78° vertical**, 110.43° horizontal at 16∶9 |
| Browser rendering | 2 mm near plane, 3 m far plane, same WebGL renderer with scissor for PiP |

[Eye-in-hand at pickup](screenshots/heavy/heavy-wrist-grasp.png) · [Follow view with wrist PiP](screenshots/heavy/heavy-wrist-pip.png)

The aim passes between the two pads. The eye and jaws inherit the same interpolated seven joints. Both wrist views draw a 6 mm radius target ring even with the workspace hidden. The existing operator and simulated sensor cameras remain separate.

Run `.venv-Darwin/bin/python -m tools.heavy_wrist_audit` for [lens-to-triangle distances](../tools/heavy_wrist_audit.py). The nominal red UL3 workbench sweep samples H every 50 ms, then 21 positions on each unloaded rise with nine pitch/yaw combinations and both jaw states. The low standby box is sampled on a 3 × 3 × 3 grid with the tool keyed, both jaw states and the head in either seat. The audit uses the MuJoCo bench mesh and reduced `heavy.glb` meshes for the robot. In the 756 sampled rise configurations, no gripper or jaw edge crossed a frame, receiver or detached-head triangle. Values are minimum distances from the optical centre in mm.

| Surface | H stroke | Manual rises | Standby box |
|---|---:|---:|---:|
| Frame | 14.934 | 10.843 | 8.299 |
| Forearm (ArmUpper) | 12.997 | 21.702 | 58.474 |
| ArmWrist | 56.946 | 56.946 | 57.278 |
| Nearest jaw | 12.601 | 12.601 | 12.601 |
| DetachHead including p42 | 19.710 | 57.451 | 199.826 |
| PitchCradle including magazine | 43.742 | 109.940 | 206.949 |
| Workbench | 100.338 | 88.406 | 102.959 |

A 5 mm radius lens envelope leaves 3.299 mm at the tightest sample. Prefer a remote sensor board with a miniature close-focus head. Confirm the full bracket, fasteners, cable bend radius, suspension travel and swept clearances against the full STEP assembly before fabrication. Sampling omits intermediate poses, arbitrary parking errors and dynamic flex. Reduced link triangles also overlap around the wrist assembly even in the original keyed pose. Resolve those interfaces against the source CAD. The lens survey alone cannot certify the installation.

Strain-relieve the lead on the housing, leave separate service loops for J7 and J6, then clip it along the outboard forearm and upper arm, away from jaw pivots and magazine guides. Allow slack at swivel, elbow and shoulder. Check both hard stops for cable twist. A secondary wide overview can mount on a fixed gantry above and outboard of the shoulder, aimed across the table and receiver. Survey that bracket separately.

## Coupling loads

按 **M** 查看 p42 夹持载荷或锁紧后的结合部读数。去除左后轮外侧悬空的 p80 后，整车估算 22.95391206940 kg。黑色模块及握把共 1.65227524052 kg，重心相对 p25 底面为 (40.062, −5.314, 57.730) mm。白色弹舱、设备舱及桁架留在云台。夹持峰值为 18.694 N、0.629 N·m。[五类工况与结构建议](HEAVY_REPORT.md#装头连接结合部受力分析与实车结构建议)列出静载、入槽、行驶冲击、云台和发射的实测仿真反力。撞墙的剪切及弯矩峰值分别达 289.833 N 和 24.946 N·m。

## Geometry and limits

- p42 横杆沿局部 X，截面 10 × 10 mm。相对模块基准的抓点为 (14, 0, 127) mm，双爪绕轴对称闭合 0.4198018 rad。初始胶垫至握把每侧 26.15 mm。6 mm 是接近指示范围，实际夹取还会检查两指闭合、姿态、速度和横向误差。错误夹取会暂停。刚性抓持约束给出合力和合矩，未模拟胶垫打滑。
- 车体 FLU 下中立对接基准为 (0, −1, 218.139814) mm。装配时云台偏航 −0.55 rad。通过 **I** 查看工作台进出、搬运和水平插入路径，手动参考速度上限 0.40 m/s。使用动态的 stow_reference 与 dock_tip 发送目标，stow_tip 已含悬架补偿。
- 两端停稳后再开合。**H** 的优化轨迹在 10.4 s 抓稳、13.7 s 提起、18.6 s 到槽口、19.7 s 锁紧、25 s 归位。标称关节速度和加速度峰值分别为 1.194 rad/s、14.93 rad/s²。收臂后通过避让扇区限制俯仰，避免弹舱或枪口扫到手臂。
- VR 客户端需移动到 arm.park_grip_m，再释放离合并退出。停在槽口时仍禁止发射。键盘使用 **0** 完成同一段退回。自动与手动均以实际锁紧状态通知裁判。

## Verification

[VR tests](../tests/test_heavy_vr_arm.py) cover calibrated packets, capture, tracking loss, clamping and return. [Workbench tests](../tests/test_heavy_workbench.py) exercise both teams, parking errors and firing. [Chrome tests](../tests/test_heavy_ui.mjs) use a real browser and simulated hardware. An isolated 1536 × 960 Chrome run with PiP enabled reported 60 FPS at each of six HUD readings 850 ms apart. Concurrent browser tests can lower that rate. No real headset or physical robot was used in this validation.

[手柄夹持画面](screenshots/heavy/heavy-vr.jpg) · [工作区](screenshots/heavy/heavy-workspace.png) · [操作手视角](screenshots/heavy/heavy-operator.png)
