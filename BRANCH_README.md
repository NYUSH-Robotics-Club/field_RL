# cross_tunnel · 过洞步兵仿真与姿态回归

本分支从 [V1.3（1.3.0）](README.md) 保留完整的场地、物理引擎和浏览器客户端。重点是伸缩姿态边界、连续切换和车体运动时的稳定性。所有专题文件按仓库相对路径列在 [BRANCH_FILES.txt](BRANCH_FILES.txt)。

## V1.3 一键试车与团队调试

重装 2、5 席已接入 [VR 机械臂](docs/heavy-vr-arm-report.md)和[双轴云台与 42 mm 模块](docs/HEAVY_REPORT.md#42-mm-module-and-interlocks)。按 L 点动、I 查看工作区、H 自动装拆。M 和 O 显示锁紧、限幅和裁判状态。未锁紧时禁止供弹和发射。仅橙色 p42 握把和黑色发射模块留在己方工作台上，白色弹舱和桁架固定在车上，出生位按 H 即可装头并同步裁判。自由训练有 200 发，UL3 正赛在补给区按 J 用 10 金币兑换 1 发，再按 F 或在操作手视角点左键。按 M 查看[装头连接结合部受力](docs/HEAVY_REPORT.md#装头连接结合部受力分析与实车结构建议)。参见[受力测试](tests/test_heavy_dock_loads.py)与[工作台及命中测试](tests/test_heavy_workbench.py)。参见[联锁测试](tests/test_heavy_42mm_launcher.py)与[遥操作测试](tests/test_heavy_vr_arm.py)。

UL3 默认混编支持直接刷写哨兵（席位 0、3）、过洞步兵（1、4）和 [CAD 重装](docs/HEAVY_REPORT.md)（2、5）。将 [heavy_ethercat.cpp](profiles/control/heavy_ethercat.cpp) 刷到席位 2，按 H 让机械臂装头，归位后再按 H 拆头。按 [8765 比赛房指南](deploy/vscode/README.md#直接刷写-8765-比赛房)启动监听。保存后浏览器自动加载新程序，按 K 调整八项参数或回滚最近 12 版，按 M 查看轮端遥测。详见[混编席位测试](tests/test_cross_sentry_live_flash.py)和[浏览器测试](tests/test_flash_ui.mjs)。

在独立房间按 [CAD 标注规范](docs/cad-annotation-spec.md)检查轮组与底盘，配合 [drive.h](profiles/control/drive.h) 编译运动程序，保存后观察席位版本和车辆响应。自定义车辆的试车结果只覆盖已标注的结构，伸缩姿态与原生库仍需在内置 `cross` 上回归。

- [Real→Sim 与 Sim→Real 审计](docs/sim2real-audit.md)列出可复用的代码、参数和需要上车复核的项目。[导入器](tools/import_cad_robot.py)处理带标注的模型，[车辆装配](arena/custom_robot.py)将模型接入仿真。
- 按 [VS Code 指南](deploy/vscode/README.md)运行 **RM-Sim: One-Click Real→Sim & Live Tune (Watch)**，或用 [CLI](tools/rmsim_cli.py) 的 `quickstart` 命令。保存后自动构建并检查，支持[按席刷写、调参与回滚](arena/flash.py)。仅更新仿真席位。
- 通过房间准入检查的成员均可调试。[车型锁](arena/debug_lock.py)跨房间独占，写入冲突返回 `409 Conflict`。[房间管理](arena/rooms.py)的 `--max-rooms` 默认 4 间，含默认房，超限返回 `429 Too Many Requests`。参阅[在线复验](docs/workflow-verification.md)。

## 启动与复现

从仓库根目录运行，需要 [uv](https://docs.astral.sh/uv/getting-started/installation/)。浏览器地址为 <http://127.0.0.1:8765/>，用 Ctrl+C 停服。

```sh
sh start.sh --field ul3 --profile cross --open
```

按 **M** 查看轮端遥测。检查混编时将 `cross` 换为 `mixed`，按 **C** 确认驾驶席车型。复现姿态问题时优先运行下方的独立压力测试，避免在队友使用的房间重置场地。

## 从输入到仿真帧

| 环节 | 代码与资料 |
|---|---|
| 席位输入与显示 | [web/app.js](web/app.js) 采集输入，[web/vehicles.js](web/vehicles.js) 解析当前车型，[web/cross.js](web/cross.js) 和 [样式](web/cross.css) 更新状态面板，[web/arena.js](web/arena.js) 绘制关节姿态 |
| 房间与车辆 | [server.py](server.py) 接收消息，[session.py](arena/session.py) 分配席位，[world.py](arena/world.py) 推进物理，[cross.py](arena/cross.py) 组合车辆模型并发布状态 |
| 底盘与原生库 | [cross_motion.py](arena/cross_motion.py) 处理四轮运动，[cross_native.py](arena/cross_native.py) 封装本地控制库。接口与平台范围见[底盘说明](docs/cross-motion.md)、[原生运动说明](docs/native-motion.md) |
| 姿态边界与云台 | [cross_gimbal.py](arena/cross_gimbal.py) 维护姿态规划和状态切换。核对到位窗口、同步暂停、路面扰动和反复伸缩场景时对照[姿态压力测试](tests/test_cross_posture_stress.py)及[云台文档](docs/cross-gimbal.md) |
| 发射机构与裁判 | [cross_shooter.py](arena/cross_shooter.py) 维护模拟机构状态，[cross_referee.py](arena/cross_referee.py) 处理裁判状态与补给，[league.py](arena/league.py) 处理场地计分。参阅[仿真判定文档](docs/cross-shooter.md)与[比赛规则](docs/rules.md) |
| UC 联动 | [cross_vision.py](arena/cross_vision.py)、[rune.py](arena/rune.py) 和 [web/rune.js](web/rune.js) 覆盖模拟相机与机关显示，详见[UC 说明](docs/uc-rune.md) |
| 资源与工程记录 | [local-models/](local-models/) 包含模型、原生库和 [cross-definition/](local-models/cross-definition/) 资源。[固件建议记录](docs/crosstunnel-firmware-recommendations.md) 与仿真代码分开维护，桌面测试结果只覆盖仿真环境 |

## 混编检查

- 在 UL3 混编房间选择红方或蓝方 02，核对桌面与[操作手 HUD](web/operator.js)的队伍金币、购买资格和战亡倒计时。[单局裁判](arena/rmul.py)负责交易与复活结算。
- 战亡或停用时装甲灯变暗。满足返航条件时仅底盘可低速移动，复活后恢复队色。金币买活和低速返航是 [UL3 仿真扩展](docs/rmul-2027-rules.md)。
- 在 UC 混编房间，过洞步兵和哨兵均可使用装甲辅瞄与能量机关跟踪。按 **O** 查看本席 HUD，按 **N** 切换 RGB 识别与卡尔曼轨迹显示。跨席位行为见[联动测试](tests/test_universal_aim_and_rune.py)。
- [CrossTunnel 固件建议](docs/crosstunnel-firmware-recommendations.md)单独列出仿真观察和待验证事项。本分支的回归范围限于模拟器。

## 回归与压力测试

以下命令在仓库根目录执行。单项压力测试包含运动中切换姿态、重复伸缩、UL3 颠簸和随机输入。全组命令包含这项测试，预取 UC 参考几何可避免跳过跨场地用例。

```sh
export UV_PROJECT_ENVIRONMENT=".venv-$(uname -s)"
uv sync --locked --python 3.12
. "$UV_PROJECT_ENVIRONMENT/bin/activate"

# V1.3 调试锁、房间隔离与容量
python -m unittest tests.test_workflow_v2

# 单独复测姿态，或完整执行 test_cross_*.py
python -B -m unittest -v tests.test_cross_posture_stress
python -B -c 'from tools.scene import reference; reference()'
python -B -m unittest discover -s tests -p 'test_cross_*.py' -v

# 混编兼容、房间状态与浏览器模块（Node.js 22.15+）
python -B -m unittest -v tests.test_mixed_fleet tests.test_session
python -m unittest tests.test_rmul_2027_rules tests.test_operator_vision tests.test_universal_aim_and_rune
node --test tests/test_cross_ui.mjs
# 安装 Node Playwright 与 Chrome 后，在临时房间验证完整界面
python -m tools.check_live_ui
```

| 排查范围 | 回归入口 |
|---|---|
| 底盘、原生库、整车集成 | [运动](tests/test_cross_motion.py) · [原生库](tests/test_cross_native.py) · [物理世界](tests/test_cross_world.py) |
| 姿态与模拟机构状态 | [云台](tests/test_cross_gimbal.py) · [姿态压力](tests/test_cross_posture_stress.py) · [机构](tests/test_cross_shooter.py) |
| 裁判、跨模块与前端 | [裁判集成](tests/test_cross_combat.py) · [UC 视觉](tests/test_cross_rune_vision.py) · [界面](tests/test_cross_ui.mjs) · [混编](tests/test_mixed_fleet.py) |
