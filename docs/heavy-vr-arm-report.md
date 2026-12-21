# Heavy VR arm and head interface

[The VR bridge](../tools/vr_heavy_bridge.py) and [arm controller](../arena/heavy_vr.py) share the automatic transfer's latch with the simulated 42 mm launcher and two-axis turret. This link controls the simulator only.

## Operator controls

Select a CAD Heavy seat. In the default UL3 mixed lineup the zero-based Heavy seats are 2 and 5. Open **M** to see link state, the measured tool centre in vehicle FLU metres, all eight driven joint angles, jaw state and latch status. **O** shows the latch, VR link, clamp reason, ammunition, heat and module state in the operator HUD. Leave O before using **L** or **I**. **I** toggles the current operating volume. The sphere marks the projected command, amber for a clamp. The ring at the dock pickup point turns green within 6 mm.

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

To return the head, drive back to the original workbench pose. Use **2**, close the jaws, use **1**, then open on the table and press **0** to retract. A release in transit retains the load. Re-engage and open again at the destination. The gripper stays closed on tracking loss while carrying. **H** can finish a partial transfer. A complete automatic stroke including withdrawal takes 27.6 seconds.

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

源文件 `底盘放大版-3.STEP` 的 SHA-256 为 `15bcecadf4f1da72b109514947a921fb3796ec3a5051980f4261f3d525336487`。 **实体路径尚未通过。** 原始 STEP 网格显示腕部自碰撞。当前轨迹只供仿真和排查，不能下发实车。

八轴机械臂通过 J6 四连杆闭环驱动腕部。夹爪以 `GRASP_PITCH = −10°` 抓住 p72，向车内抬升，保持模块水平。10.4 s 抓稳，13.7 s 提起，18.6 s 到槽口，19.8 s 锁紧，27.6 s 收臂。

During capture, transport and withdrawal the hand follows `rz(SERVICE) @ ry(GRASP_PITCH)`. The head stays level at `rz(SERVICE)`. The weld rotates the head by +10° in the hand frame and translates its origin to keep the same p72 TCP. The four-bar uses the exported J6 branch with a 70 mm fixed link, 33 mm crank, 69.260378 mm coupler and 39 mm rocker. The two passive joints are solved from the crank angle.

The reference speed limit is 0.40 m/s, reduced to 0.09 m/s within 50 mm of pickup. A 60 ms moving average smooths the reference. The controller limits the predicted joint step to 2.1 rad/s before filtering. The suite checks driven joint speeds and accelerations against 3 rad/s and 90 rad/s². Use `reference_m` for relative commands and `ee_m` for the actual jaw centre. The 6 mm alignment ring indicates proximity. Closure, joint rates, residual orientation and pad position still gate acquisition.

In unloaded motion, yaw adds to J6 and pitch subtracts from J7. At the park point, offsets are limited to −0.015…+0.020 rad pitch and ±0.040 rad yaw. On the rise they expand to −0.025…+0.030 and ±0.050 rad and return to zero by 255 mm of travel. Elsewhere in the low box, during alignment, under load and at automatic handoff the offsets are zero. Press **0** to retract before leaving indexing mode.

## Eye-in-hand mount

The virtual eye follows the Gripper downstream of J7. The lens centre is (−44, 5, −93) mm relative to J7. It aims at the TCP (−0.4, −4, −117.288283) mm with a vertical field of view of 78°, near plane 2 mm and far plane 3 m. The operator and perception cameras remain separate.

Run `.venv-Darwin/bin/python -B -m tools.heavy_wrist_audit`. Both UL3 seats are sampled every 50 ms during transfer, at 21 positions on each unloaded rise with nine angle pairs and two jaw states, and at 27 points in the park box with both jaw states. The table gives optical-centre distances to reduced meshes in mm.

| Surface | Transfer | Manual rises | Standby box |
|---|---:|---:|---:|
| Frame | 17.854 | 14.878 | 32.597 |
| ArmWrist | 64.086 | 64.097 | 69.242 |
| JawB | 18.634 | 18.634 | 18.634 |
| DetachHead | 12.032 | 117.971 | 336.736 |
| PitchCradle | 35.620 | 149.934 | 342.338 |
| Workbench | 72.721 | 69.750 | 67.064 |

A 5 mm radius envelope leaves 7.032 mm at the closest sample. This check excludes brackets, cables and flex. The [raw STEP path audit](HEAVY_REPORT.md#路径限制) separately detects internal wrist intersections.

## Coupling loads

整车估算 22.825886 kg，四轮各 0.504070 kg，可拆件 1.862431 kg。p228 连接处底垫随 DetachHead 移动。若将其固定，p286 抽出 10 mm 即重叠 17,818.693 mm³。按 1350 kg/m³ 复合材料估算，改用 1120、1350、2700 kg/m³ 时分别为 178.18、214.77、429.54 g。重合的 p265 J1-J2侧板-2 去重一次（−74.909 g）。夹爪两套舵机各 54 g，按实体体积在壳体与舵盘间分摊，消除重复计重（−108 g）。p166、p69 沿 Y 修正 +0.150633 mm。

Press **M** for the active load. During transport, the p72 reaction peaks at 18.857 N and 0.501 N·m. At the dock, the largest simulated wall impact gives 239.715 N of shear and 20.472 N·m of bending. See [mass properties, five load cases and test results](HEAVY_REPORT.md). The rigid grasp, 6 mm alignment assistance and 65 mm suspension compensation use simulator state. Physical slip and real headset tracking remain unverified.
