# UL3 哨兵自主决策与地面导航验收

2026-12-15 · 第三阶段 · MuJoCo 教学仿真 · UL3 · 哨兵（`sentry`）

选择红方 01，按 **C** 选择「自主决策 (BT)」并启用。也可单独选择循环巡航、中央驻留或返回补给。按 **M** 展开轮端和裁判遥测，按 **O** 切换操作手视角。手动驾驶接管，空格制动并退出导航。

## 第三阶段回归记录

下表及截图记录引入 RMUL 2027 正赛裁判之前的版本。现行单局规则、仿真边界及回归方式见 [RMUL 2027 单局裁判对照](rmul-2027-rules.md)。

Playwright 在 Mac 上启动 Chrome，连接两个独立的本机 UL3 临时房间。`SENTRY_URL` 指向哨兵房间，`ODIN1_URL` 指向标准样车房间。两者都使用临时录像目录。浏览器测试与截图期间，控制台错误和页面异常均为 0。

| 测试 | 通过 | 失败 | 跳过 | 运行方式 |
| --- | ---: | ---: | ---: | --- |
| Python 全量 | 255 | 0 | 0 | `.venv-Darwin/bin/python -m unittest discover -s tests -p "test_*.py"`，耗时 1108.055 秒 |
| JavaScript 全量 | 17 | 0 | 0 | Playwright 自带 Node.js 执行 `"$NODE" --test tests/*.mjs`，同时设置两个房间地址 |
| [Sentry UI 单独运行](../tests/test_sentry_ui.mjs) | 7 | 0 | 0 | `SENTRY_URL=… "$NODE" --test tests/test_sentry_ui.mjs`，这 7 项已包含在全量结果中 |

- **[驾驶席与 M 面板](screenshots/sentry/ul3-sentry-autonomous.png)**　红方 01 行驶中，车体和轮组完整可见。菜单显示「自主决策 (BT)」、估计位姿、地图与回波，左侧同时显示四轮转速、舵角、行程和裁判状态。
- **[操作手 HUD](screenshots/sentry/ul3-sentry-autonomous-hud.png)**　左下角显示「Odin1 地面导航」和「自主 · 接敌」。双方六车血量、场地定位、功率与缓冲均可见。
- **模式与接管**　依次启用中央驻留、巡航、返回补给和自主决策。验证关闭导航、W 接管、轮速响应、空格制动、红方 02 隐藏导航，以及哨兵 → 重载样车 → 哨兵。
- **实时分支**　默认插件搜索时也会显示「自主 · 接敌」。浏览器同时核对 WebSocket 中的 `engagement_active=true`、`bt_branch=center`、`bt_node=go_center` 和 `bt_state=RUNNING`。

## 第三阶段架构

| 模块 | 数据与职责 |
| --- | --- |
| [Odin1 零作弊导航](odin1-sentry-nav.md) | 接收一次开局放置指令，随后用轮速、转向反馈、陀螺和单台 Odin1 局部点云从空图定位建图。标准样车和哨兵共享导航核心。[AST 测试](../tests/test_odin1_zero_cheat.py)检查依赖、传感器和房间边界。 |
| [行为树](sentry-autonomous-decision.md) | 参考 `pb2025_sentry_behavior` 的条件检查与黑板设计，用 Python 实现。每步依据本席裁判信息、公开控区状态和估计位姿，按停车、撤退补给、争夺中央、巡逻的优先级选择目标。 |
| [UL3 裁判](../arena/cross_referee.py) | 正赛参见 [RMUL 2027](rmul-2027-rules.md)。自由训练两队补给中心关于原点镜像，半径均为 0.40 m。裁判独立计算己方入区与恢复。存活且最近 1 秒未受伤时每 100 ms 恢复 4 HP，空弹持续满足条件 1 秒后补满。 |
| [默认接敌插件](../arena/sentry_engage.py) | `Room` 省略策略或收到 `None` 时注入 `VisionEngagementPolicy`。只有哨兵自主模式调用，补给驻留时仍保持底盘制动。可显式注入 `NullEngagementPolicy()`。插件和裁判使用仿真世界数据，导航核心不接收这些场景数据。 |

[集成前的接口清单](sentry-integration-brief.md) 记录了 `a3f29a5` 的旧结构。本版哨兵启用裁判，状态包含全场及单车的 `referee`、上装关节和功率遥测。操作手视角显示本车状态、双方血量和功率缓冲，过洞步兵专用帮助保持隐藏。

## 从 STEP 到物理模型

- [提取脚本](../tools/build_sentry.py)读取 `Sentry-CAD/sentry.STEP` 的 982 个实例，去除重叠板件及游离线缆。约 492 万个原始三角面简化为 79,337 个，9 个图元，[GLB](../local-models/sentry.glb) 共 1,077,532 字节。近、中、远三档分别为 54,790、21,580、10,217 面。CAD 依赖独立安装在 `/tmp/cad-tools-venv`。
- 以电池对侧为 +X 前方，+Y 向左，+Z 向上。长宽高约 577.8 × 577.8 × 544.7 mm，静态离地间隙 19.1 mm。采用 22 个碰撞盒和四个等效滚动接触体。轮组转向全行程按半径 360.7 mm 的外接圆规划。
- [质量预算](../local-models/sentry-budget.json)按实体体积和材料估计，底盘 11.625 kg，上部总成 4.436 kg（原固定载荷预算）。整车质心相对车体原点为 (−6.72, −1.13, 53.32) mm，惯量张量对角项为 (0.527, 0.557, 0.666) kg·m²。全向轮接触采用等效轴向惯量。整车质量、悬挂参数和光学中心均未经实车标定。
- [轮组定义](../local-models/sentry-model.json)按右前、左前、左后、右后排列。右前与左后为半径 76.5 mm 的固定全向轮，另两轮为半径 48 mm 的舵轮。按共同接地面调平，四轮独立预载悬挂，行程 −8 至 +12 mm。参考 `rm-cboard-control-sentry@a1dd7ec` 的底盘输入和最短转向约定，按实际轮心投影速度，可反转轮速。仿真只施加电机力矩，普通档与加速档上限分别为 0.9 与 1.8 m/s。

## 早期底盘与导航实测（`76e26ab`）

[Odin1](odin1-sentry-nav.md) 安装点为车体系 (0.11845, −0.06477, 0.24017) m，偏航 −28.67°，按 CAD 外壳前面中心估算。以 240 × 180、15 Hz 实时扫描。沿用主分支的已知场地、仿真位姿和近距停车检查，回波更新动态占用。低通道和高台始终禁行。单雷达有视场盲区，手动驾驶和其他车辆推挤不在自主导航验收范围内。

| 独立检查 | 实测 |
|---|---|
| UL3 普通与浮雕地垫、UC、墙面接触、急转和急刹 | 30,888 步，最大倾角 4.29°，约 1.80 m/s 急刹距离 0.325 m。无翻覆、非有限数值或 MuJoCo 警告 |
| 八向平移、双向旋转、±1.5°、±4°、±8° 坡道 | 33,600 步，坡上制动稳定后 0.898 秒内最大滑移 2.63 mm。轮组整圈视觉离地误差小于 0.65 mm |
| Mac 两种地面中央 → 三个巡航点 → 补给，另加两次临时阻路 | 119,327 步，12 次到达，最大误差 21.8 mm。相邻车位均有车时可返回补给 |
| 联想从双方通道口及高台旁驶向中央 | 54,902 步，4 次到达。蓝方出口先有车阻挡，移走后通行。另测 8 个贴墙起点，均保持制动 |
| 上述导航累计 | 174,229 步，按 2 ms 检查完整外接圆。低通道、高台、非法接触均为 0，离禁区最近 0.489 m |
| 自动化回归 | Python 208/208（原有 188 项、新增 20 项），零跳过。Node.js 14/14，含 Chrome 实际操作。联想另跑哨兵 Python 测试 20/20 |

临时障碍测试在两车中心相距 1.07 m 以上时放置障碍车。早期脚本曾把两车直接叠放，触发求解器警告。该无效场景已修正并重跑。

浏览器验证了四种车型切换、加速制动、轮端反馈、三种导航和手动接管。Mac 上 Chrome 的 Metal 渲染回调约 60 次/秒，强制使用 SwiftShader 时约 2 次/秒。两次发布包验收均无控制台错误。软件渲染在高负载下曾触发输入超时，仍保留 250 ms 失联停车保护。[正面](screenshots/sentry/front.png) · [侧面](screenshots/sentry/side.png) · [俯视](screenshots/sentry/top.png) · [碰撞盒、轮心、质心与雷达](screenshots/sentry/quarter-markers.png) · [场内近景](screenshots/sentry/ul3-near.png) · [驾驶席导航](screenshots/sentry/ul3-navigation.png)。独立测试脚本、日志及更多截图保存在本机 `results/sentry-qa/`。

## 历史双机发布记录（`76e26ab`）

Mac 的 launchd 和联想的 systemd 用户服务均使用 `--field ul3 --profile sentry`。版本目录 `76e26ab12-sentry-20261215T055050Z` 的 323 个文件哈希一致，旧版本与录像均保留。联想首次切换因缺少 curl 触发回滚，改用 Python 标准库检查后重新启动成功。

[Mac 状态](http://127.0.0.1:8765/api/status) 和 [联想状态](http://10.209.84.51:8765/api/status) 均返回 `ok=true`、`field=ul3`、`profile=sentry`、`chassis.name=哨兵`。两端均验证六车状态流、模型加载、三种导航选项和 Odin1 点云及深度图外参。线上截图在 `results/sentry-qa/mac-live.png` 和 `results/sentry-qa/lenovo-live.png`。
