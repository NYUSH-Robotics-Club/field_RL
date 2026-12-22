# heavy · 重装步兵、七轴机械臂与 Quest 3 遥操作

本分支保留 [V1.3（1.3.0）](README.md) 完整仿真。首次阅读建议先看[重装状态总览](docs/HEAVY_STATUS.md)，再按下方九类索引查找代码和数据。[BRANCH_FILES.txt](BRANCH_FILES.txt) 按路径排序，每行一个相对仓库根目录的文件名，包含重装专用文件和共用的仿真、调试与测试入口。

UL3 现使用原有红蓝倒角工作台做刚体接触。[限位检查](arena/heavy_clearance.py)使用[原件凸包](local-models/heavy-hulls.npz)，检查每个臂段、双爪和完整发射模块。Y 进入控臂模式后，用 L 点动向工作台推杆，观察 `clamp_reason=workbench`。收臂后云台偏航受限，超出时转动底盘。见[分段净空、旧版穿透区间和复测方法](docs/HEAVY_REPORT.md#刚性工作台净空)。

## V1.3 一键试车与团队调试

安装 [uv](https://docs.astral.sh/uv/getting-started/installation/) 后，从仓库根目录启动 UL3 混编房间。按 Ctrl+C 停服。

```sh
sh start.sh --field ul3 --profile mixed --open
```

1. 选择红方 03（席位 2）或蓝方 03（席位 5）。留在出生位，按 **I** 查看工作区。工作台上只有橙色握把和黑色发射模块，白色弹舱与桁架固定在车上。
2. 按 **H** 自动装头，按 **M** 观察锁紧状态和结合部受力。约 19.7 秒锁紧，约 25 秒收臂。等机械臂退回待机位再发射。回到原位后再按 **H** 拆头。
3. 自由训练可直接按 **F** 发射。UL3 正赛先在补给区按 **J** 换弹，再按 **F**，也可按 **O** 进入操作手视角后点左键。
4. 在浏览器驾驶重装，点击比分牌下方的模式按钮或按 **Y** 切换到 VR 控臂。房间密钥正确时桥接程序沿用浏览器席位。此时底盘制动，禁止云台瞄准和发射。按 **L** 可测试三轴转腕与抓取。按 **V** 查看[腕部视角](docs/screenshots/heavy/heavy-wrist.png)，按 **Shift+P** 开[腕部画中画](docs/screenshots/heavy/heavy-wrist-pip.png)。
5. 模块放稳或锁紧后按 **Y** 返回键鼠控车。等自动归位完成再开车。参见[手柄映射、七个电机的轴线与仿真限位](docs/heavy-vr-arm-report.md)和[控制模式实拍](docs/screenshots/heavy/heavy-rotation.png)。

在 [8765 比赛房](deploy/vscode/README.md#直接刷写-8765-比赛房)调试底盘时，将 [heavy_ethercat.cpp](profiles/control/heavy_ethercat.cpp) 刷到仿真席位 2 或 5。按 **K** 调参或回滚，按 **M** 复核轮端遥测。

## 模型来源与实车边界

本分支当前与 main 的 heavy.STEP 七轴版本同步。另一份底盘放大版-3.STEP 八轴模型保留在历史提交 `801f0c5`。两者的关节和网格不可混用。七个电机分别控制 J1–J7，p39 转台单列。电机硬限位和四杆摇臂销需实物复核。

日常试车直接加载仓库里的 GLB 和参数账本。重建时先核对原始 STEP。文件只暂存于建模机仓库外，换机后请替换本地路径。

```sh
shasum -a 256 /Users/jin/Documents/ChatGPT/Infantry/Heavy-CAD/heavy.STEP
# f113d804a85603ed840d5b8810a852b2f3777479722aaac246d575d9d414951b
```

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

### 5. 重装物理、七轴机械臂、结合部受力与 VR 遥操作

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

- **tests**　[test_armor_vision.py](tests/test_armor_vision.py)、[test_cross_sentry_live_flash.py](tests/test_cross_sentry_live_flash.py)、[test_cross_shooter.py](tests/test_cross_shooter.py)、[test_cross_ui.mjs](tests/test_cross_ui.mjs)、[test_cross_world.py](tests/test_cross_world.py)、[test_flash_ui.mjs](tests/test_flash_ui.mjs)、[test_heavy_42mm_launcher.py](tests/test_heavy_42mm_launcher.py)、[test_heavy_cad_and_arm.py](tests/test_heavy_cad_and_arm.py)、[test_heavy_dock_loads.py](tests/test_heavy_dock_loads.py)、[test_heavy_modes.py](tests/test_heavy_modes.py)、[test_heavy_ui.mjs](tests/test_heavy_ui.mjs)、[test_heavy_vr_arm.py](tests/test_heavy_vr_arm.py)、[test_heavy_workbench.py](tests/test_heavy_workbench.py)、[test_mixed_fleet.py](tests/test_mixed_fleet.py)、[test_mixed_fleet_ui.mjs](tests/test_mixed_fleet_ui.mjs)、[test_odin1_room.py](tests/test_odin1_room.py)、[test_operator_vision.mjs](tests/test_operator_vision.mjs)、[test_operator_vision.py](tests/test_operator_vision.py)、[test_profiles.py](tests/test_profiles.py)、[test_quickstart.py](tests/test_quickstart.py)、[test_rmul_2027_rules.py](tests/test_rmul_2027_rules.py)、[test_rune.py](tests/test_rune.py)、[test_sentry_physics.py](tests/test_sentry_physics.py)、[test_sentry_ui.mjs](tests/test_sentry_ui.mjs)、[test_session.py](tests/test_session.py)、[test_sim2real_flash.py](tests/test_sim2real_flash.py)、[test_workflow_v2.py](tests/test_workflow_v2.py)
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
