# infantry · 哨兵、行为树与 Odin1 导航

本分支保留 [V1.3（1.3.0）](README.md) 完整仿真。查找具体文件可打开 [BRANCH_FILES.txt](BRANCH_FILES.txt)，每行一个相对仓库根目录的路径。首次阅读建议从房间驱动 [nav_session.py](arena/nav_session.py) 开始，分别跟进观测、决策和车辆状态。

## V1.3 一键试车与团队调试

重装 2、5 席已接入 [VR 机械臂](docs/heavy-vr-arm-report.md)和[双轴云台与 42 mm 模块](docs/HEAVY_REPORT.md#42-mm-module-and-interlocks)。按 L 点动、I 查看工作区、H 自动装拆。M 和 O 显示锁紧、限幅和裁判状态。未锁紧时禁止供弹和发射。仅橙色 p42 握把和黑色发射模块留在己方工作台上，白色弹舱和桁架固定在车上，出生位按 H 即可装头并同步裁判。自由训练有 200 发，UL3 正赛在补给区按 J 用 10 金币兑换 1 发，再按 F 或在操作手视角点左键。按 M 查看[装头连接结合部受力](docs/HEAVY_REPORT.md#装头连接结合部受力分析与实车结构建议)。参见[受力测试](tests/test_heavy_dock_loads.py)与[工作台及命中测试](tests/test_heavy_workbench.py)。参见[联锁测试](tests/test_heavy_42mm_launcher.py)与[遥操作测试](tests/test_heavy_vr_arm.py)。

UL3 默认混编支持直接刷写哨兵（席位 0、3）、过洞步兵（1、4）和 [CAD 重装](docs/HEAVY_REPORT.md)（2、5）。将 [heavy_ethercat.cpp](profiles/control/heavy_ethercat.cpp) 刷到席位 2，按 H 让机械臂装头，归位后再按 H 拆头。按 [8765 比赛房指南](deploy/vscode/README.md#直接刷写-8765-比赛房)启动监听。保存后浏览器自动加载新程序，按 K 调整八项参数或回滚最近 12 版，按 M 查看轮端遥测。详见[混编席位测试](tests/test_cross_sentry_live_flash.py)和[浏览器测试](tests/test_flash_ui.mjs)。

用 [VS Code 任务](.vscode/tasks.json) 将哨兵 GLB、[旁注](profiles/cad-import-example.json)和示例控制器导入独立房间。先核对轮组、质量和传感器安装位置，再回到内置 `sentry` 席位复测行为树和 Odin1。自定义几何不会自动继承哨兵的自主决策。导航仍只能读取本车观测包。

- [Real→Sim 与 Sim→Real 审计](docs/sim2real-audit.md)列出可复用的代码、参数和需要上车复核的项目。[导入器](tools/import_cad_robot.py)处理带标注的模型，[车辆装配](arena/custom_robot.py)将模型接入仿真。
- 按 [VS Code 指南](deploy/vscode/README.md)运行 **RM-Sim: One-Click Real→Sim & Live Tune (Watch)**，或用 [CLI](tools/rmsim_cli.py) 的 `quickstart` 命令。保存后自动构建并检查，支持[按席刷写、调参与回滚](arena/flash.py)。仅更新仿真席位。
- 通过房间准入检查的成员均可调试。[车型锁](arena/debug_lock.py)跨房间独占，写入冲突返回 `409 Conflict`。[房间管理](arena/rooms.py)的 `--max-rooms` 默认 4 间，含默认房，超限返回 `429 Too Many Requests`。参阅[在线复验](docs/workflow-verification.md)。

## 启动并观察

安装 [uv](https://docs.astral.sh/uv/getting-started/installation/) 后执行下列命令。浏览器进入 UL3，按 **C** 查看红方 01 并选择「自主决策 (BT)」。手动驾驶会交还控制权。若需检查混编席位，把 `sentry` 换为 `mixed`。用 Ctrl+C 停服。

```sh
sh start.sh --field ul3 --profile sentry --open
```

## 代码索引

| 关注点 | 文件与分工 |
|---|---|
| 房间和物理步进 | [server.py](server.py) 接收 WebSocket 消息，[session.py](arena/session.py) 管理席位与回放，[world.py](arena/world.py) 推进物理并同步裁判状态 |
| 观测边界 | [lidar.py](arena/lidar.py)、[Odin1 配置](profiles/lidar/odin1.json)、[nav_adapter.py](arena/nav_adapter.py)、[nav_packet.py](arena/nav_packet.py) 构成单雷达、轮端反馈和陀螺观测入口 |
| 定位与规划 | [nav_localization.py](arena/nav_localization.py) 估计位姿，[nav_grid.py](arena/nav_grid.py) 维护高程栅格与路径，[nav_motion.py](arena/nav_motion.py) 记录短时移动点簇，[navigation.py](arena/navigation.py) 生成导航指令 |
| 决策与接管 | [nav_session.py](arena/nav_session.py) 管理每局观测与驾驶权。[bt_engine.py](arena/bt_engine.py) 定义行为树节点，[sentry_bt.py](arena/sentry_bt.py) 实现黑板、任务切换和补给决策，[sentry_engage.py](arena/sentry_engage.py) 接收本车的 RGB 视觉结果 |
| 补给区裁判 | [world.py](arena/world.py) 的 `_update_supply` 提交车体位置，[cross_referee.py](arena/cross_referee.py) 的 `update_zones` 判定己方区域、受击暂停和恢复。行为树读取 `in_supply_zone`、`healing`，由裁判更新生命值。[league.py](arena/league.py) 独立处理控区计分 |
| 车辆与模型 | [sentry.py](arena/sentry.py) 组装混合驱动底盘和发射机构仿真，[sentry_gimbal.py](arena/sentry_gimbal.py) 维护云台状态。[cross.py](arena/cross.py) 提供共用物理逻辑。模型和预算在 [local-models/](local-models/)，生成与预览见 [build_sentry.py](tools/build_sentry.py)、[preview_sentry.py](tools/preview_sentry.py) |
| 浏览器 | [navigation.js](web/navigation.js) 展示模式和遥测，[vehicles.js](web/vehicles.js) 解析席位，[arena.js](web/arena.js) 渲染模型，[operator.js](web/operator.js) 绘制 HUD，[app.js](web/app.js) 绑定输入 |

**零作弊范围**　导航核心从空图开始，只能消费观测包。裁判独立结算。装甲检测只使用标定相机的 RGB 图像，目标真值不会进入跟踪器或导航。排查时分别阅读[导航设计](docs/odin1-sentry-nav.md)、[隔离审计](docs/ODIN1_ZERO_CHEAT_REPORT.md)、[自主决策](docs/sentry-autonomous-decision.md)和[哨兵验收报告](docs/SENTRY_REPORT.md)。

## 计时与返航

[Odin1](arena/lidar.py) 每秒扫描 15 次，每次保留 240 × 180 条射线。并行扫描后，[栅格更新](arena/nav_grid.py) 先筛选高度，再计算平面坐标。物理步长 2 毫秒，目标 500 Hz。用[一致性测试](tests/test_scan_parity.py)核对串行结果，用[性能报告](docs/perf-and-ue-evaluation.md)对照短测和持续负载。

[RMUL 2027 单局裁判](arena/rmul.py) 管理 UL3 团队金币和购买资格。哨兵不能增购额度。战亡时装甲灯熄灭，具备返航条件的车辆只能低速移动底盘。红方 01 自主哨兵可返回补给区。买活与返航均为[仿真扩展](docs/rmul-2027-rules.md)，不适用于 UL1。

## 复现出生点与中央区对抗

[评估器](tools/train_sentry_adversarial.py) 使用混编 UL3 房间，从第一个物理步启用红 01 自主导航。运行 `python -m tools.train_sentry_adversarial --jobs 4` 可逐场输出 JSON，追加 `--sweep` 可比较参数。场景覆盖平地和浮雕出发、双车争点、撤退补给和多种蓝方路线。参阅[基线与对抗结果](docs/sentry-adversarial-report.md)和[回归用例](tests/test_sentry_adversarial.py)。

## 从仓库根目录复测

```sh
export UV_PROJECT_ENVIRONMENT=".venv-$(uname -s)"
uv sync --locked --python 3.12
. "$UV_PROJECT_ENVIRONMENT/bin/activate"

# V1.3 调试锁、房间隔离与容量
python -m unittest tests.test_workflow_v2

python -B -c 'from tools.scene import reference; reference()'
python -m unittest tests.test_scan_parity tests.test_rmul_2027_rules tests.test_sentry_adversarial
python -m tools.perf_room --profiles mixed --modes manual auto
python -m tools.perf_room --profiles mixed --digest

# 快速检查隔离边界、混编和补给决策
python -B -m unittest -v tests.test_odin1_zero_cheat tests.test_mixed_fleet tests.test_sentry_bt

# 模型、底盘、上装、导航、视线、房间和长轨迹
python -B -m unittest discover -s tests -p 'test_sentry_*.py' -v
python -B -m unittest discover -s tests -p 'test_odin1_*.py' -v
python -B -m unittest -v tests.test_lidar tests.test_depth tests.test_league tests.test_session
python -B -m unittest -v tests.verify_odin1

# 需 Node.js、Playwright 和 Chrome，自动开临时房间
python -m tools.check_live_ui
```

[轨迹测试](tests/test_odin1_trajectory.py) 和 [整局验证](tests/verify_odin1.py) 耗时较长。重复运行 `--digest` 可比较相同输入下的物理与房间状态摘要。
