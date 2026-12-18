# Heavy VR arm and head interface

[The VR bridge](../tools/vr_heavy_bridge.py) and [arm controller](../arena/heavy_vr.py) share the automatic transfer's latch with the simulated 42 mm launcher and two-axis turret. This link controls the simulator only.

## Operator controls

Select a CAD Heavy seat. In the default UL3 mixed lineup the zero-based Heavy seats are 2 and 5. Open **M** to see link state, the measured tool centre in vehicle FLU metres, all seven joint angles, jaw state and latch status. **O** shows the latch, VR link, clamp reason, ammunition, heat and module state in the operator HUD. Leave O before using **L** or **I**. **I** toggles the current operating volume. The sphere marks the projected command, amber for a clamp. The ring at the dock pickup point turns green within 6 mm.

| Input | Result |
|---|---|
| **L** | Enter or leave keyboard indexing. Entry shows the wireframe. |
| **↑ / ↓**, **← / →**, **PgUp / PgDn** | Jog forward/back, left/right and up/down. |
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

按 **M** 查看 p42 夹持载荷或锁紧后的结合部读数。去除左后轮外侧悬空的 p80 后，整车估算 22.95391206940 kg。黑色模块及握把共 1.65227524052 kg，重心相对 p25 底面为 (40.062, −5.314, 57.730) mm。白色弹舱、设备舱及桁架留在云台。夹持峰值为 18.694 N、0.629 N·m。[五类工况与结构建议](HEAVY_REPORT.md#装头连接结合部受力分析与实车结构建议)列出静载、入槽、行驶冲击、云台和发射的实测仿真反力。撞墙的剪切及弯矩峰值分别达 289.833 N 和 24.946 N·m。

## Geometry and limits

- p42 横杆沿局部 X，截面 10 × 10 mm。相对模块基准的抓点为 (14, 0, 127) mm，双爪绕轴对称闭合 0.4198018 rad。初始胶垫至握把每侧 26.15 mm。6 mm 是接近指示范围，实际夹取还会检查两指闭合、姿态、速度和横向误差。错误夹取会暂停。刚性抓持约束给出合力和合矩，未模拟胶垫打滑。
- 车体 FLU 下中立对接基准为 (0, −1, 218.139814) mm。装配时云台偏航 −0.55 rad。通过 **I** 查看工作台进出、搬运和水平插入路径，末端速度上限 0.18 m/s。使用动态的 stow_reference 与 dock_tip 发送目标，stow_tip 已含悬架补偿。
- 两端停稳后再开合。**H** 的优化轨迹在 10.4 s 抓稳、13.7 s 提起、18.6 s 到槽口、19.7 s 锁紧、25 s 归位。标称关节速度和加速度峰值分别为 1.194 rad/s、14.93 rad/s²。收臂后通过避让扇区限制俯仰，避免弹舱或枪口扫到手臂。
- VR 客户端需移动到 arm.park_grip_m，再释放离合并退出。停在槽口时仍禁止发射。键盘使用 **0** 完成同一段退回。自动与手动均以实际锁紧状态通知裁判。

## Verification

[VR tests](../tests/test_heavy_vr_arm.py) cover calibrated packets, capture, tracking loss, clamping and return. [Workbench tests](../tests/test_heavy_workbench.py) exercise both teams, parking errors and firing. [Chrome tests](../tests/test_heavy_ui.mjs) use a real browser and simulated hardware. No real headset or physical robot was used in this validation.

[手柄夹持画面](screenshots/heavy/heavy-vr.jpg) · [工作区](screenshots/heavy/heavy-workspace.png) · [操作手视角](screenshots/heavy/heavy-operator.png)
