# UL3 哨兵自主决策 · 第二阶段

在 UL 3V3 选择哨兵和红方 01，按 C 打开驾驶席菜单，选择「自主决策 (BT)」并启用。手动驾驶、空格制动、离席和 250 ms 输入超时都会撤销导航。沿用[地面导航的房间约束](odin1-sentry-nav.md)。比赛和自由训练均可用。此模式只在 MuJoCo 教学仿真内运行，默认策略不执行接敌动作。

## 优先级与抢占

每次给物理步生成控制量前，按从上到下的顺序重新判断条件。当前分支持续运行时，更高优先级的条件仍然可以抢占它。

```text
ReactiveFallback sentry
├─ stop           比赛结束或本车阵亡 → brake
├─ retreat_heal   低血量或弹量耗尽，保持至恢复
│  ├─ 己方补给区内 → hold_supply
│  └─ 区外 → go_supply，受击期间请求 spin_evade
├─ center         中央区存在且未被己方稳控 → go_center
└─ patrol         在中央区循环选取可通行的巡航点
```

- HP ≤ 40% 或弹量为零时进入补给分支。只有 HP ≥ 90% 且弹量大于零才解除。400 HP 的哨兵在 160 HP 进入，在 360 HP 解除。进入己方补给区就制动，即使仍在受击冷却期。死亡会清除本次撤退记忆。
- 中央区无主、对方持有或对方仍在激活时，目标为 (0, 0)。己方单独持有且无对方激活时，根据当前估计位置与实时占用图在中央区半径 0.78 m 的圆上选择巡航点。控制权和激活宽限期由 [League](rules.md) 管理。未提供中央区时也会巡逻。
- 切换目标时清除旧路径和速度指令，保留定位与地图，重新检查净空并扫视规划。GroundMap 由局部回波在线建立，跟踪横穿障碍。两侧低通道和高台均禁入。撤退期间的旋转请求只在扫视或行驶时生效，制动、避障和脱困优先。

## 上游实现与本地映射

浅克隆参考版本为 [SMBU PolarBear pb2025_sentry_behavior @ d111b63](https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_sentry_behavior/tree/d111b635d326775c6c19aa12500a0bbd6a27a588)。下表的文件路径相对于该版本。本项目独立实现 Python 节点，无需 ROS、Nav2 或 BehaviorTree.CPP。

| 上游位置与实际行为 | 对应实现 |
| --- | --- |
| `params/sentry_behavior.yaml` 选择 `rmul_2025`，轮询频率 5 Hz。`behavior_trees/rmul_2025.xml` 在 `KeepRunningUntilFailure → ForceSuccess → ReactiveSequence` 中依次执行开赛检查、旋转、状态检查和固定目标发布。 | 由房间物理时钟驱动，2 ms 一步。将失败时阻断后续动作的门控改写为高优先级分支。根节点采用 `ReactiveFallback`，同类选择器见 `behavior_trees/dev_rm.xml` 的 `test_is_detect_enemy`。 |
| `check_game_start` 通过 `IsGameStatus` 检查阶段 4 和剩余时间 0–420 秒，失败时发布零速。 | `stop` 读取本局结束标志和本车 HP。比赛时限由 UL3 房间决定，自由训练无倒计时。 |
| `check_robot_status` 与 `plugins/condition/is_status_ok.cpp` 检查 HP ≥ 200、热量 ≤ 350、弹量 ≥ 0。检查失败且 RFID 未检测到己方补给区时，`PubNav2Goal` 发布 (0, 0, 0)。 | `_needs_supply` 使用比例和空弹判定。热量保留为遥测。补给位置使用本地出生位，中央区使用本地原点。 |
| `dev_rm.xml` 的 `test_go_to_supply` 外层 HP 下限为 350，`rmul_supply` 子树进入己方非兑换补给区后反复检查 HP ≥ 399 和热量 ≤ 100，区外用 `SendNav2Goal`。 | 将示例中的不同进入与恢复门槛建模为 40% / 90% 滞回。`hold_supply` 按裁判占区状态停车，裁判独立结算恢复。 |
| 比赛树发布固定目标 (4.65, −3.5, 0)。`IsRfidDetected` 提供 `center_gain_point` 端口。该比赛 XML 中没有控区归属分支或循环巡逻表。 | 中央区争夺、失守后回防和区内巡航是本项目的 UL3 规则扩展。 |
| 比赛树用 `PublishSpinSpeed`，开发树 `test_attacked_feedback` 使用 `IsAttacked` 和定时 `PublishTwist`。 | 裁判记录最近实际扣血时间。区外撤退受击时产生一次随状态更新的底盘旋转请求。 |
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

仿真器使用全场几何生成测距回波，裁判独立判定各席占区。所有导航模式均使用[同一套轮速、转向反馈、陀螺和 Odin1 定位](odin1-sentry-nav.md)，不读取任何车辆的仿真位姿。单台 Odin1 仍有侧后方和近距离盲区。

## 补给结算

这些参数是本项目的训练假设。UL3 的裁判以车辆中心点到己方补给点的距离 ≤ 0.40 m 判定入区。普通地面红方 0 的位置为 (−4.75, 2.72)，浮雕地面为 (−4.75, 2.55)。蓝方 1 的两个坐标同时取反。位置取自 `terrain.spawns`，与 `Navigator.home` 的红方 01 目标一致。

场地初始化时和此后每 20 ms 采样位置。同一步先结算命中。存活、在己方区内且最近 1000 ms 未受伤的车，每个 100 ms 边界回复 4 HP，至本车上限。弹量为零时连续满足补给条件 1 秒补满，离区或受伤会重新计时。部分弹量保持原值。规则适用于 UL3 带裁判的底盘，包括手动驾驶。其他场地不结算补给。

裁判快照增加 `in_supply_zone`、`healing`、`last_damage_ms`（无记录为 null）和 `under_fire`。满血、死亡和受击等待时 `healing` 为 false。

## 接口与验证

启用消息为 `{"type":"navigation","seat":0,"enabled":true,"mode":"autonomous"}`。沿用导航续期和手动接管协议。现场 `navigation` 同步本车 `in_supply_zone` 与 `healing`。自主模式保持 `mode` 不变，用 `bt_goal` 表示当前路线，`goal` 表示实际坐标。`bt_state` 为节点返回值，`bt_branch`、`bt_node` 分别显示根分支和叶节点，`state` 仍报告规划、行驶、驻留或阻塞。另有 `spin_evade` 与 `engagement_active`。

`Room` 经由 `NavigationSlot` 向 `SentryDriver` 传入进程内的 `engagement_policy`。协议为 `evaluate(world, seat, blackboard, now_s) -> dict`。默认 `NullEngagementPolicy` 只返回 `{'active': False}`。仅自主模式在扫视、正常行驶或中央驻留时查询扩展。适配器允许扩展提供现有仿真控制字段，忽略目标标识和路线改写。默认与普通导航模式保持五元组。扩展拥有 world 参数，必须信任其实现并独立审查其数据来源。第二阶段不包含目标选择、瞄准或开火策略。

- [Python 测试](../tests/test_sentry_bt.py)覆盖节点抢占、时钟、补给、状态切换、地面保护、插件和房间遥测。
- [界面测试](../tests/test_sentry_ui.mjs)覆盖车型限制、分支显示和模式切换。设置 `SENTRY_URL` 时，浏览器测试还会操作一个独立的本机 UL3 哨兵房间。
