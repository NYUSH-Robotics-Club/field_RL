# Sentry simulation integration map

Line numbers are one-based and inclusive at `a3f29a5`. Paths start at the repository root.
Sentry has a fixed upper load. Its `World.shooter`, `World.gimbal` and `World.referee` are all `None`.
On the wire, top-level `referee` is `null`. Per-car referee and upper joint data are absent.

## Profile selection and construction

| Location | Responsibility |
| --- | --- |
| `arena/sentry.py:17-36` | `INSTALLED` checks for both assets. `definition()` reads `local-models/sentry-model.json`. `info()` adds wheels and Odin1 to the chassis metadata. |
| `arena/world.py:11-43`, `arena/world.py:51-79` | `PROFILES` advertises installed Sentry. `World.__init__` selects the builder, compiles terrain and creates a `SentryCart` per spawn. Cross owns the optional systems. |
| `server.py:268-273`, `server.py:300-303` | `main()` chooses the initial profile and starts `Room`. |
| `arena/session.py:317-319`, `arena/session.py:75-107` | `Room.command()` queues profile changes. `Room.load()` calls the world factory, clears old inputs and resets seat assignments. |
| `arena/sentry.py:65-141` | `_preloads()`, `_assembly()` and `build()` create one free root with Frame inertia, four suspended carriers, four wheels and two steering hinges. |
| `arena/sentry.py:158-185`, `arena/sentry.py:207-262` | `SentryCart.__init__` binds MuJoCo addresses. `drive()` updates wheel and steering effort. `telemetry()` returns `angle`, `travel`, `steer`, `rpm` in FR, FL, RL, RR order. |

## CAD and asset contract

- `tools/build_sentry.py:205-293` — `measure()` establishes the local frame, leveled hubs and Odin1 pose.
- `tools/build_sentry.py:379-393`, `tools/build_sentry.py:403-427` — `partition()` and `budget()` separate mass accounting from visual grouping.
- `local-models/sentry-budget.json:1960-1992` — `sections.chassis_only` includes rolling gear. `fixed_upper` includes Odin1. `local-models/sentry-model.json:20-28` reports whole-vehicle mass and CoM.
- `tools/build_sentry.py:570-636`, `tools/build_sentry.py:652-727` — `collision_region()`, `assemble()` and `collision()` produce the panel and upper proxies. Box sizes are half extents.
- `tools/build_sentry.py:730-817`, `tools/preview_sentry.py:31-65` — `glb()` writes nine root meshes. `read_glb()` checks names, hub translations, hash and triangle counts.
- `arena/lidar.py:49-58`, `arena/lidar.py:137-142` — `_profile()` and `Scanner.__init__` use the fixed extrinsics from `local-models/sentry-model.json:768-810`.
- [Geometry measurements](../local-models/sentry-upper-geometry.json) document the shipped pose. This file is for reference only.

## WebSocket and state flow

| Location | Responsibility |
| --- | --- |
| `server.py:72-107`, `server.py:237` | `ws_connect()` queues JSON requests from `/ws`. |
| `arena/session.py:423-460`, `arena/session.py:241-261` | `Room.run()` drains the queue. `Room.command()` normalizes seat input and notifies navigation. |
| `arena/session.py:337-373`, `arena/world.py:227-260` | `Room.advance()` selects controls. `World.step()` gives Sentry only the first five fields, between MuJoCo steps 1 and 2. |
| `arena/world.py:306-343` | `World.frame()` emits chassis pose, IMU, speed, power and `cars[i].drive`. It adds optional Cross state separately. |
| `arena/session.py:386-421`, `server.py:183-195` | `Room.publish()` adds profile, chassis, drivers and navigation, then serializes JSON. `send_states()` forwards the latest packet. There is no separate protocol module. |
| `web/app.js:442-472`, `web/app.js:385-432` | `connect()` retains the newest state. `animate()` calls `accept()`, which loads changed assets, updates seats and passes the state to the arena and HUD. |

## Cross simulation state for comparison

- `arena/cross.py:492-527`, `arena/cross.py:569-594` — `build()` includes optional articulated bodies. `CrossCart.__init__` records joint and actuator addresses.
- `arena/cross_gimbal.py:761-778`, `arena/cross.py:949-959` — `GimbalController.state()` supplies status. `CrossCart.telemetry()` samples joint positions from MuJoCo for `drive.gimbal.joints`.
- `arena/cross_shooter.py:306-330`, `arena/cross.py:929-948` — `ShooterController.state()` and `CrossCart.telemetry()` supply Cross-only display data.
- `arena/cross.py:966-999`, `arena/cross_referee.py:73-90` — `CrossCart.armor_world()` supplies plate poses. `Referee.__init__` reads the plate list.
- `arena/cross_referee.py:223-247` — `Referee.snapshot()`, `team_hp()` and `frame()` publish per-car HP and heat, team HP and event history.
- `arena/world.py:193-215`, `arena/world.py:328-335` — `World._power()` handles chassis power. `World.frame()` adds watts and buffer data to the car and drive records.

## Model loading and animation

- `server.py:140-143`, `web/arena.js:950-965` — `file()` serves `local-models/sentry.glb`. `Arena.load()` uses `GLTFLoader` and discards stale loads.
- `web/arena.js:992-998`, `web/arena.js:1045-1055` — `Arena.update()` prepares the asset once, creates per-seat models and snapshots poses.
- `web/arena.js:674-740` — `prepareSentry()` expects mesh children directly under the scene. It batches Frame paint and rails, separates steering forks and shares detail levels.
- `web/arena.js:742-788` — `sentryRobot()` builds the hub hierarchy. `syncDrive()` interpolates vertical travel, steering and wheel angle. The four number badges are visual overlays.
- `web/arena.js:814-857`, `web/arena.js:1131-1160` — `drivePose()`, `copyDrive()` and `snapshot()` retain two samples. `Arena.draw()` blends them and stops after wheel animation for Sentry.
- `web/arena.js:553-584`, `web/arena.js:622-632` — Cross uses `crossRobot()` and `joint()` to interpolate the three reported joint orientations on nested Three.js groups.

## Controls and HUD

- `web/index.html:78-95`, `web/index.html:145-146`, `web/index.html:184` — keyboard hints, touch buttons, profile choices and the `app.js` entry point.
- `web/app.js:22-45`, `web/app.js:66-77`, `web/lab.js:5-8` — `press()`, `release()` and `startControlLoop()` drive `control()`. Sentry sends only `f`, `l`, `r`, `boost` and `brake` with type `input`.
- `web/app.js:202-210`, `web/app.js:229-263` — keyboard events select the Sentry motion keys. Operator mouse handling is Cross-only. Touch buttons share `press()`.
- `web/app.js:297-322`, `web/app.js:340-375` — `hud()` selects desktop or operator display. `updateMenus()` gates profile-specific controls.
- `web/index.html:46-59`, `web/vehicles.js:11-50` — `sentryTelemetry()` binds M and fills the wheel table via `wheelReadings()`.
- `web/cross.js:146-192`, `web/cross.js:214-226`, `web/operator.js:287-326` — `updateCross()` refreshes the desktop panel. `updateCrossHud()` handles operator vitals and event history.
