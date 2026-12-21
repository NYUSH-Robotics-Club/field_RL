# heavy · 重装步兵、八轴机械臂与 Quest 3 遥操作

本分支保留 [V1.3（1.3.0）](README.md) 完整仿真。首次阅读建议先看[重装状态总览](docs/HEAVY_STATUS.md)，再按下方九类索引查找代码和数据。[BRANCH_FILES.txt](BRANCH_FILES.txt) 按路径排序，每行一个相对仓库根目录的文件名，包含重装专用文件和共用的仿真、调试与测试入口。

## V1.3 一键试车与团队调试

安装 [uv](https://docs.astral.sh/uv/getting-started/installation/) 后，从仓库根目录启动 UL3 混编房间。按 Ctrl+C 停服。

```sh
sh start.sh --field ul3 --profile mixed --open
```

1. 选择红方 03（席位 2）或蓝方 03（席位 5）。留在出生位，按 **I** 查看工作区。工作台上只有橙色握把和黑色发射模块，白色弹舱与桁架固定在车上。
2. 按 **H** 自动装头，按 **M** 观察锁紧状态和结合部受力。19.8 秒锁紧，27.6 秒收臂。等机械臂退回待机位再发射。回到原位后再按 **H** 拆头。
3. 自由训练可直接按 **F** 发射。UL3 正赛先在补给区按 **J** 换弹，再按 **F**，也可按 **O** 进入操作手视角后点左键。
4. 手动检查抓取时，按 **L** 点动、**V** 切换到腕部视角，或在跟随视角按 **Shift+P** 打开[腕部画中画](docs/screenshots/heavy/heavy-wrist-pip.png)。用 Quest 3 接管时，浏览器先保持观战，按[遥操作报告](docs/heavy-vr-arm-report.md)连接头显。

在 [8765 比赛房](deploy/vscode/README.md#直接刷写-8765-比赛房)调试底盘时，将 [heavy_ethercat.cpp](profiles/control/heavy_ethercat.cpp) 刷到仿真席位 2 或 5。按 **K** 调参或回滚，按 **M** 复核轮端遥测。

## 模型来源与实车边界

源文件 `底盘放大版-3.STEP` 的 SHA-256 为 `15bcecadf4f1da72b109514947a921fb3796ec3a5051980f4261f3d525336487`。

**实体路径尚未通过。** 原始 STEP 网格显示腕部自碰撞。当前轨迹只供仿真和排查，不能下发实车。 八轴机械臂通过 J6 四连杆闭环驱动腕部。夹爪以 `GRASP_PITCH = −10°` 抓住 p72，向车内抬升，保持模块水平。10.4 s 抓稳，13.7 s 提起，18.6 s 到槽口，19.8 s 锁紧，27.6 s 收臂。

p228 连接处底垫随 DetachHead 移动。若将其固定，p286 抽出 10 mm 即重叠 17,818.693 mm³。按 1350 kg/m³ 复合材料估算，改用 1120、1350、2700 kg/m³ 时分别为 178.18、214.77、429.54 g。重合的 p265 J1-J2侧板-2 去重一次（−74.909 g）。夹爪两套舵机各 54 g，按实体体积在壳体与舵盘间分摊，消除重复计重（−108 g）。p166、p69 沿 Y 修正 +0.150633 mm。

整车 22.825886 kg，可拆模块 1.862431 kg，四轮各 0.504070 kg。详见[惯量、五类结合部载荷与验证结果](docs/HEAVY_REPORT.md)。

质量来自体积与材料估算。夹持使用刚性约束，手动对位仍有吸附和真值补偿。实车装调前请复核[导轨干涉与结合部载荷](docs/HEAVY_REPORT.md)，并在真实 Quest 3 上验收接管和断连恢复。

## 代码与资料索引

### 1. 可迁移部署 Skill

- **.agents/skills/rm-step-to-sim-deploy**　[SKILL.md](.agents/skills/rm-step-to-sim-deploy/SKILL.md)
- **.agents/skills/rm-step-to-sim-deploy/references**　[deploy-commands.md](.agents/skills/rm-step-to-sim-deploy/references/deploy-commands.md)、[pipeline-checklist.md](.agents/skills/rm-step-to-sim-deploy/references/pipeline-checklist.md)

### 2. 重装文档与报告

- **仓库根目录**　[README.md](README.md)
- **deploy/vscode**　[README.md](deploy/vscode/README.md)
- **docs**　[HEAVY_REPORT.md](docs/HEAVY_REPORT.md)、[HEAVY_STATUS.md](docs/HEAVY_STATUS.md)、[camera.md](docs/camera.md)、[cross-shooter.md](docs/cross-shooter.md)、[ethercat.md](docs/ethercat.md)、[heavy-vr-arm-report.md](docs/heavy-vr-arm-report.md)、[perf-and-ue-evaluation.md](docs/perf-and-ue-evaluation.md)、[rmul-2027-rules.md](docs/rmul-2027-rules.md)、[sim-real-sim-guide.md](docs/sim-real-sim-guide.md)、[sim2real-audit.md](docs/sim2real-audit.md)、[workflow-verification.md](docs/workflow-verification.md)
- **docs/screenshots/heavy**　[heavy-assembling.png](docs/screenshots/heavy/heavy-assembling.png)、[heavy-firing.png](docs/screenshots/heavy/heavy-firing.png)、[heavy-mounted.png](docs/screenshots/heavy/heavy-mounted.png)、[heavy-operator.png](docs/screenshots/heavy/heavy-operator.png)、[heavy-rear-left.png](docs/screenshots/heavy/heavy-rear-left.png)、[heavy-stowed.png](docs/screenshots/heavy/heavy-stowed.png)、[heavy-vr.jpg](docs/screenshots/heavy/heavy-vr.jpg)、[heavy-workspace.png](docs/screenshots/heavy/heavy-workspace.png)、[heavy-wrist-grasp.png](docs/screenshots/heavy/heavy-wrist-grasp.png)、[heavy-wrist-pip.png](docs/screenshots/heavy/heavy-wrist-pip.png)
- **docs/verification/workflow-v2**　[debug-http.json](docs/verification/workflow-v2/debug-http.json)
- **profiles**　[README.md](profiles/README.md)

### 3. CAD 转换、路径与手眼审计工具

- **arena**　[cad_package.py](arena/cad_package.py)
- **profiles**　[cad-manifest.schema.json](profiles/cad-manifest.schema.json)
- **tools**　[build_cross.py](tools/build_cross.py)、[build_heavy.py](tools/build_heavy.py)、[build_sentry.py](tools/build_sentry.py)、[cad_sources.py](tools/cad_sources.py)、[heavy_dock_cad.py](tools/heavy_dock_cad.py)、[heavy_path_audit.py](tools/heavy_path_audit.py)、[heavy_wrist_audit.py](tools/heavy_wrist_audit.py)、[import_cad_robot.py](tools/import_cad_robot.py)

### 4. 纯 STEP 导出模型与参数账本

- **仓库根目录**　[.gitignore](.gitignore)
- **local-models**　[heavy-budget.json](local-models/heavy-budget.json)、[heavy-head-geometry.json](local-models/heavy-head-geometry.json)、[heavy-model.json](local-models/heavy-model.json)、[heavy-shooter.json](local-models/heavy-shooter.json)、[heavy.glb](local-models/heavy.glb)

### 5. 重装物理、八轴机械臂、结合部受力与 VR 遥操作

- **仓库根目录**　[server.py](server.py)
- **arena**　[cart.py](arena/cart.py)、[cross.py](arena/cross.py)、[cross_referee.py](arena/cross_referee.py)、[cross_shooter.py](arena/cross_shooter.py)、[fiducials.py](arena/fiducials.py)、[heavy.py](arena/heavy.py)、[heavy_arm.py](arena/heavy_arm.py)、[heavy_dock.py](arena/heavy_dock.py)、[heavy_vr.py](arena/heavy_vr.py)、[league.py](arena/league.py)、[rmul.py](arena/rmul.py)、[rune.py](arena/rune.py)、[sentry.py](arena/sentry.py)、[sentry_gimbal.py](arena/sentry_gimbal.py)、[session.py](arena/session.py)、[terrain.py](arena/terrain.py)、[world.py](arena/world.py)
- **fields**　[ul3.glb](fields/ul3.glb)
- **local-models**　[cross-shooter.json](local-models/cross-shooter.json)
- **profiles**　[heavy.json](profiles/heavy.json)

### 6. EtherCAT 控制程序与在线烧录配置

- **.vscode**　[launch.json](.vscode/launch.json)、[tasks.json](.vscode/tasks.json)
- **arena**　[debug_lock.py](arena/debug_lock.py)、[drive_abi.py](arena/drive_abi.py)、[flash.py](arena/flash.py)
- **profiles**　[heavy-ethercat.json](profiles/heavy-ethercat.json)、[heavy-ethercat.rmcar.json](profiles/heavy-ethercat.rmcar.json)
- **profiles/control**　[drive.h](profiles/control/drive.h)、[ethercat.cpp](profiles/control/ethercat.cpp)、[heavy_ethercat.cpp](profiles/control/heavy_ethercat.cpp)
- **profiles/control/ethercat**　[cycle.h](profiles/control/ethercat/cycle.h)
- **tools**　[build_drive.py](tools/build_drive.py)、[quickstart.py](tools/quickstart.py)、[rmsim_cli.py](tools/rmsim_cli.py)
- **web**　[drive-worker.js](web/drive-worker.js)

### 7. Quest 3 VR 桥接、一键启动与房间工具

- **仓库根目录**　[pyproject.toml](pyproject.toml)、[start.cmd](start.cmd)、[start.sh](start.sh)、[uv.lock](uv.lock)
- **arena**　[rooms.py](arena/rooms.py)
- **tools**　[benchmark_rooms.py](tools/benchmark_rooms.py)、[room_link.py](tools/room_link.py)、[vr_heavy_bridge.py](tools/vr_heavy_bridge.py)、[vr_launcher.py](tools/vr_launcher.py)

### 8. 前端 3D 渲染、腕部视角、画中画与操作手 HUD

- **arena**　[camera_config.py](arena/camera_config.py)
- **profiles**　[camera-hikvision.json](profiles/camera-hikvision.json)
- **web**　[app.js](web/app.js)、[arena.js](web/arena.js)、[camera.js](web/camera.js)、[index.html](web/index.html)、[match.js](web/match.js)、[operator.css](web/operator.css)、[operator.js](web/operator.js)、[rooms.js](web/rooms.js)、[style.css](web/style.css)、[team-ui.js](web/team-ui.js)、[vehicles.js](web/vehicles.js)

### 9. 重装自动化测试与混编回归

- **tests**　[test_armor_vision.py](tests/test_armor_vision.py)、[test_cross_sentry_live_flash.py](tests/test_cross_sentry_live_flash.py)、[test_cross_shooter.py](tests/test_cross_shooter.py)、[test_cross_ui.mjs](tests/test_cross_ui.mjs)、[test_cross_world.py](tests/test_cross_world.py)、[test_flash_ui.mjs](tests/test_flash_ui.mjs)、[test_heavy_42mm_launcher.py](tests/test_heavy_42mm_launcher.py)、[test_heavy_cad_and_arm.py](tests/test_heavy_cad_and_arm.py)、[test_heavy_dock_loads.py](tests/test_heavy_dock_loads.py)、[test_heavy_ui.mjs](tests/test_heavy_ui.mjs)、[test_heavy_vr_arm.py](tests/test_heavy_vr_arm.py)、[test_heavy_workbench.py](tests/test_heavy_workbench.py)、[test_mixed_fleet.py](tests/test_mixed_fleet.py)、[test_mixed_fleet_ui.mjs](tests/test_mixed_fleet_ui.mjs)、[test_odin1_room.py](tests/test_odin1_room.py)、[test_operator_vision.mjs](tests/test_operator_vision.mjs)、[test_operator_vision.py](tests/test_operator_vision.py)、[test_profiles.py](tests/test_profiles.py)、[test_quickstart.py](tests/test_quickstart.py)、[test_rmul_2027_rules.py](tests/test_rmul_2027_rules.py)、[test_rune.py](tests/test_rune.py)、[test_sentry_physics.py](tests/test_sentry_physics.py)、[test_sentry_ui.mjs](tests/test_sentry_ui.mjs)、[test_session.py](tests/test_session.py)、[test_sim2real_flash.py](tests/test_sim2real_flash.py)、[test_workflow_v2.py](tests/test_workflow_v2.py)
- **tools**　[check_live_ui.py](tools/check_live_ui.py)

## 从仓库根目录复测

先检查 CAD、装拆、遥操作、发射联锁和受力，再检查混编席位在线刷写。浏览器用例需要 Node.js、Playwright 和 Chrome。

```sh
export UV_PROJECT_ENVIRONMENT=".venv-$(uname -s)"
uv sync --locked --python 3.12
. "$UV_PROJECT_ENVIRONMENT/bin/activate"
python -B -m unittest discover -s tests -p 'test_heavy_*.py'
python -B -m unittest -v tests.test_cross_sentry_live_flash
OPERATOR_PYTHON="$(command -v python)" node --test tests/test_heavy_ui.mjs
```
