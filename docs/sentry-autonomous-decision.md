# UL3 哨兵自主决策 · 第三阶段

在 UL 3V3 选择哨兵和红方 01，按 **C** 打开驾驶席菜单，选择「自主决策 (BT)」并启用。按 **M** 查看轮端与裁判遥测，按 **O** 进入操作手视角。比赛和自由训练均可用，仅在 MuJoCo 教学仿真内运行。

房主启用后可按 **C** 选择蓝方 01，手动开车进场，也可选择观战。红方 01 会继续自主运行。再次按 **C** 即可切换或关闭红方 01 的导航。任何人坐回红方 01 后，按移动键或空格即可接管，松开按键后可在同一局重新启用。任一成员点击「重置」并确认后，所有车辆回到出发位，保留席位，导航关闭。详见[权限和会话](odin1-sentry-nav.md#权限和会话)。

![红方 01 启用自主决策，驾驶席菜单显示 Odin1 回波与估计位姿，左侧显示四轮遥测](screenshots/sentry/ul3-sentry-autonomous.png)

## 从观测到控制

每个物理步，[SentryDriver](../arena/nav_session.py) 先更新本局的定位与地图，再用本车估计位姿、本席裁判快照和公开的中央区信息更新[行为树](../arena/sentry_bt.py)。行为树选择路线目标或请求驻车。[Odin1 导航器](odin1-sentry-nav.md) 负责规划和跟随，房间注入的接敌插件单独提供仿真控制量。红蓝双方的镜像补给区由裁判独立结算。

**零作弊约束适用于导航。** 开局只接收一次放置指令，随后依靠本车轮速、舵角反馈、陀螺和单台 Odin1 局部点云，从空图开始定位建图。切换模式沿用本局观测历史。导航核心无法读取场景几何、仿真位姿或其他车辆坐标。[AST 隔离测试](../tests/test_odin1_zero_cheat.py) 检查导航依赖和房间适配边界。裁判与接敌插件可访问仿真世界，二者的场景数据不写入导航传感器包。

## 优先级与抢占

每次给物理步生成控制量前，按从上到下的顺序重新判断条件。当前分支持续运行时，更高优先级的条件仍然可以抢占它。

```text
ReactiveFallback sentry
├─ stop           比赛结束或本车阵亡 → brake
├─ retreat_heal   低血量、复活虚弱或训练时空弹，保持至恢复
│  ├─ 己方补给区内 → hold_supply
│  └─ 区外 → go_supply，受击期间请求 spin_evade
├─ center         中央区存在 → go_center，占领后留守
└─ patrol         没有中央区时使用备用巡航
```

- 正赛中 HP ≤ 40% 或处于复活虚弱状态时进入补给分支，解除虚弱且 HP ≥ 90% 时退出。自由训练还会因空弹返回，并等待补满。400 HP 的哨兵在 160 HP 进入，在 360 HP 解除。进入己方补给区就制动，正赛受击不暂停回血。死亡会清除本次撤退记忆。
- 中央区可用时持续执行占领任务。原点受阻或蓝方激活时，导航器选择区内可达的驻留点。移动障碍逼近时，先按预测间距选择侧移方向。占领后保持同一个导航任务，控制权和激活宽限期由 [League](rules.md) 管理。
- 切换任务时清除旧路径和速度指令，保留定位与地图。自主模式根据开局朝向和实时回波确认出口，省去固定扫视。两侧低通道和高台均禁入。只有位于中央区、受击且驻留点周围净空足够时才执行防御旋转。行驶、撤退、补给和脱困时保留导航器的转向指令。详见[对抗验证报告](sentry-adversarial-report.md)。

## 上游实现与本地映射

浅克隆参考版本为 [SMBU PolarBear pb2025_sentry_behavior @ d111b63](https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_sentry_behavior/tree/d111b635d326775c6c19aa12500a0bbd6a27a588)。下表的文件路径相对于该版本。本项目独立实现 Python 节点，无需 ROS、Nav2 或 BehaviorTree.CPP。

| 上游位置与实际行为 | 对应实现 |
| --- | --- |
| `params/sentry_behavior.yaml` 选择 `rmul_2025`，轮询频率 5 Hz。`behavior_trees/rmul_2025.xml` 在 `KeepRunningUntilFailure → ForceSuccess → ReactiveSequence` 中依次执行开赛检查、旋转、状态检查和固定目标发布。 | 由房间物理时钟驱动，2 ms 一步。将失败时阻断后续动作的门控改写为高优先级分支。根节点采用 `ReactiveFallback`，同类选择器见 `behavior_trees/dev_rm.xml` 的 `test_is_detect_enemy`。 |
| `check_game_start` 通过 `IsGameStatus` 检查阶段 4 和剩余时间 0–420 秒，失败时发布零速。 | `stop` 读取本局结束标志和本车 HP。比赛时限由 UL3 房间决定，自由训练无倒计时。 |
| `check_robot_status` 与 `plugins/condition/is_status_ok.cpp` 检查 HP ≥ 200、热量 ≤ 350、弹量 ≥ 0。检查失败且 RFID 未检测到己方补给区时，`PubNav2Goal` 发布 (0, 0, 0)。 | `_needs_supply` 使用血量比例、虚弱标记及训练模式空弹判定。热量保留为遥测。补给位置使用本地出生位，中央区使用本地原点。 |
| `dev_rm.xml` 的 `test_go_to_supply` 外层 HP 下限为 350，`rmul_supply` 子树进入己方非兑换补给区后反复检查 HP ≥ 399 和热量 ≤ 100，区外用 `SendNav2Goal`。 | 将示例中的不同进入与恢复门槛建模为 40% / 90% 滞回。`hold_supply` 按裁判占区状态停车，裁判独立结算恢复。 |
| 比赛树发布固定目标 (4.65, −3.5, 0)。`IsRfidDetected` 提供 `center_gain_point` 端口。该比赛 XML 中没有控区归属分支或循环巡逻表。 | 中央区争夺、失守后回防和区内驻留是本项目的 UL3 规则扩展。 |
| 比赛树用 `PublishSpinSpeed`，开发树 `test_attacked_feedback` 使用 `IsAttacked` 和定时 `PublishTwist`。 | 裁判记录最近实际扣血时间。受击时行为树可请求旋转，导航器按任务状态和净空决定是否执行。 |
| `src/pb2025_sentry_behavior_server.cpp` 将订阅消息存入全局黑板，XML 通过 `{@...}` 读取。 | 每步建立只读的 `SentryBlackboard`，每次导航启用各自持有一个行为树实例。 |

### 黑板边界

| 上游键 | 本地数据来源 |
| --- | --- |
| `referee_gameStatus` | 仿真秒数 `now_s` 与 `match_active` |
| `referee_robotStatus`、`referee_rfidStatus` | 只读取本席 `Referee.snapshot` 的 HP、上限、弹量、热量、己方补给区、恢复与受击状态 |
| `referee_eventData` | 本队标识和中央区是否存在、归属、激活队伍 |
| `nav_globalCostmap` | 导航器从空图开始积累局部回波。黑板仅接收导航状态和本车估计位姿 (x, y, yaw) |
| `detector_armors`、`tracker_target` | 可选外部 `perception` 摘要，默认空，当前分支判断不使用 |
| `referee_allRobotHP`、`referee_groundRobotPosition`、`referee_buff` | 不导入 |

仿真器使用全场几何生成测距回波。单台 Odin1 仍有侧后方和近距离盲区。

## 补给结算

正赛采用 [RMUL §3.3.2–3.3.5](rmul-2027-rules.md)。补给区为矩形，哨兵初始额度 750，整局不补弹。

以下参数仅适用于自由训练。UL3 [裁判](../arena/cross_referee.py) 以车辆中心点到己方补给点的距离 ≤ 0.40 m 判定入区。红方中心取自 `terrain.spawns` 的红方 01 出生位，与 `Navigator.home` 一致。蓝方中心关于场地原点镜像。

| 地面 | 红方中心 (m) | 蓝方中心 (m) |
| --- | --- | --- |
| 普通 | (−4.75, 2.72) | (4.75, −2.72) |
| 浮雕 | (−4.75, 2.55) | (4.75, −2.55) |

场地初始化时和此后每 20 ms 采样位置。同一步先结算命中。存活、在己方区内且最近 1000 ms 未受伤的车，每个 100 ms 边界回复 4 HP，至本车上限。弹量为零时连续满足补给条件 1 秒补满，离区或受伤会重新计时。部分弹量保持原值。训练规则适用于 UL3 自由训练带裁判的底盘，包括手动驾驶。其他场地不结算补给。

裁判快照增加 `in_supply_zone`、`healing`、`last_damage_ms`（无记录为 null）和 `under_fire`。满血、死亡和受击等待时 `healing` 为 false。

## 默认插件和遥测

启用消息为 `{"type":"navigation","seat":0,"enabled":true,"mode":"autonomous"}`。房主启用时由连接保持，其他成员启用时由红方 01 驾驶界面续期。现场 `navigation` 同步本车 `in_supply_zone` 与 `healing`。自主模式保持 `mode` 不变，用 `bt_goal` 表示当前路线，`goal` 表示实际坐标。`bt_state` 为节点返回值，`bt_branch`、`bt_node` 分别显示根分支和叶节点，`state` 仍报告规划、行驶、驻留或阻塞。`spin_evade` 报告本步实际执行的防御旋转，`engagement_active` 报告插件状态。

[Room](../arena/session.py) 在省略 `engagement_policy` 或传入 `None` 时创建 [VisionEngagementPolicy](../arena/sentry_engage.py)，经 `NavigationSlot` 交给 `SentryDriver`。需要关闭插件时显式传入 `NullEngagementPolicy()`。直接构造 `SentryDriver` 且未注入策略时仍使用空策略。

只有哨兵的自主模式调用 `evaluate(world, seat, blackboard, now_s)`。扫视、正常行驶和驻留时可以调用，补给驻留时底盘保持制动。停车、避障和脱困优先。适配器只合并约定的控制字段，插件返回的目标标识不会成为导航目标。

界面优先显示区内补给状态，其次显示插件活动，再显示行为树分支。默认插件在搜索时也会报告活动，因此「自主 · 接敌」可以与 `bt_branch=center`、`bt_node=go_center` 和 `bt_state=RUNNING` 同时出现。判断当前路线请查看 `navigation` 遥测。[操作手视角截图](screenshots/sentry/ul3-sentry-autonomous-hud.png) 左下角显示导航与插件状态。

## 第三阶段回归记录

下列数据来自第三阶段验收。后续正赛改动见 [RMUL 对照及验证](rmul-2027-rules.md#核对方式)。

- Python 全量 255 项通过，0 失败、0 跳过。[行为树测试](../tests/test_sentry_bt.py)覆盖节点抢占、时钟、补给、状态切换和房间遥测。[插件集成测试](../tests/test_sentry_autonomous_combat.py)覆盖仿真接敌、遮挡和补给驻留。
- JavaScript 全量 17 项通过，0 失败、0 跳过。单独运行的 [Sentry UI 测试](../tests/test_sentry_ui.mjs) 7 项全部通过，已包含在 17 项内。浏览器同时验证界面标签与 WebSocket 分支遥测，控制台错误和页面异常均为 0。详见[验收报告](SENTRY_REPORT.md)。
