# 过洞步兵云台：yaw 与双 pitch 电机定义

[local-models/cross-gimbal.json](../local-models/cross-gimbal.json) 是云台的定义文件，
[arena/cross_gimbal.py](../arena/cross_gimbal.py) 是从实车固件移植的控制律，
[arena/cross.py](../arena/cross.py) 负责把三轴刚体、关节与执行器装配进车体。
三者都以定义和配置的方式叠加在原车模型上：车体网格、CAD 碰撞盒和轮组都没有改动。

| 内容 | 位置 |
|---|---|
| 三台电机、轴向与减速比、铰点几何、姿态标定、换算后的 PID、假设清单 | `local-models/cross-gimbal.json` |
| 固件控制律（串级、姿态状态机、手动目标、力矩换算） | `arena/cross_gimbal.py` |
| 云台刚体与关节、发射机构挂接、遥测 | `arena/cross.py` |
| 回归测试（定义 6 项、控制律 9 项、训练室 6 项） | `tests/test_cross_gimbal.py` |

## 电机定义

原车模型包（`robot.json` 的 `gimbal` 为空）和 CAD 零件表都没有云台电机，
这里的定义取自固件 `control/board/robot_config.hpp`、
`control/board/legacy_gimbal.hpp` 与 `EcatV2_Master/.../config/damiao_motors.yaml`。

| 轴 | 型号 | 总线 | 电调 ID | 主机 ID | 模式 | 力矩上限 |
|---|---|---|---|---|---|---|
| yaw | DM4310P | CAN2 | 5 | 21 | MIT 力矩 | 4 N·m |
| 小 pitch（头部俯仰 / 找平） | DM4310P | CAN1 | 1 | 17 | MIT 力矩 | 1.28 N·m |
| 大 pitch（抬升摆臂） | DM4340P | CAN1 | 2 | 18 | MIT 力矩 | 10.24 N·m |

三台都是 MIT 力矩模式，控制律在电机码/弧度坐标里运行，位置环与速度环的驱动侧增益为 0。
`PMAX 12.5 rad`、`VMAX`、`TMAX` 按各电机型号写入定义。

## 关节、坐标与几何

云台是一条串联链：车体 → yaw → 摆臂（大 pitch）→ 头部（小 pitch）→ 发射机构。
所有刚体按伸头姿态建模，关节角 0 即伸头。

| 轴 | 关节轴 | 铰点（云台坐标） | 零位码 | 方向 | 减速比 |
|---|---|---|---|---|---|
| yaw | +Z | (0, 0, −0.03) | 1314 | +1 | 1 |
| 大 pitch | (0, −1, 0) | (0, 0, 0.02) | 12780 | +1 | 1.713305 |
| 小 pitch | (0, +1, 0) | (−0.03, 0, 0.167) | 8250 | −1 | 1 |

- 铰点、摆臂长度 0.150 m、头部尺寸（炮口 x = 0.204、夹口 x = 0.062、弹道轴 y = +0.006、摩擦轮 Ø60）
  都是从原车 CAD 上装网格量出的；`turret_yaw_offset_rad = 0`，云台零位即固件标定的车头方向，炮口指向车体 +X。
- 关节力矩 = 电机力矩 × direction × reduction，反馈力矩 = 执行器力矩 / (direction × reduction)。
  漏掉方向符号会让小 pitch 变成正反馈。
- 减速比是**假设值**：固件、模型包与 CAD 零件表都没有给出。这里按「伸缩找平」
  （缩头全程头部保持水平）由两端点码值推出 r_big = Δcode_big / Δcode_small = 5241 / 3059，
  取 r_small = 1。实测值不同，缩头姿态与走廊随之改变（见定义文件的 `assumptions`）。

## 控制律来源

控制律逐条对照 [crosstunnel-infantry](https://github.com/NYUSH-Robotics-Club/crosstunnel-infantry) 的
`control/src/modules.cpp`（`AxisController::step`、`GimbalModule::update`）、
`control/src/posture.cpp`、`control/include/infantry/config.hpp` 与
`control/board/pitch_limit_calibration.hpp`：

- 位置 → 速度 → 力矩串级，三轴增益由 `legacy_gimbal.hpp` 的原始刻度换算到 rad / s / N·m；
- 两个 pitch 共用一条五次轨迹和一个进度参数，落后的一轴会拖住另一轴的参考；
- 俯仰运动前 yaw 必须落在 ±50 码的对齐窗口内，运动期间 yaw 被冻结；
- 手动目标是**有状态**的：目标 = clamp(目标 + 增量, 实测 ± manual_lead)，再夹到小 pitch 的缓冲走廊；
- 姿态故障把参考冻结在实测位置，不向未知包络内回摆。

板级标定端点：伸头 8250 / 12780，缩头 5191 / 18021（modulo 16384 显示码）。

## 训练室里的操作

| 按键 | 作用 |
|---|---|
| ← → | 云台 yaw，正值为逆时针 |
| ↑ ↓ | 小 pitch，正值为炮口上抬 |
| Z | 缩头 |
| X | 伸头 |

固件的 C / V 姿态键在训练室已被选席与视角占用，因此改用 Z / X。
输入是 [-1, 1] 的角速度指令（yaw 3.0 rad/s、pitch 1.5 rad/s），按每周期增量累加，
等价于以固定码率累加鼠标计数。姿态键是电平式的，但规划器会锁存目标，一次点按即可完成整个过渡。

发射机构挂在头部刚体上，拨弹与击发受 `shooter_allowed()` 门控：只有伸头到位且无故障时才允许。

按 M 打开的电机面板新增「云台」区块，显示姿态、故障、是否禁止发射，以及三轴的码值、目标码与力矩。

## 实测行为

- 缩头 `extended → align_yaw → retracting → retracted` 共 727 步（1.45 s），伸头返回约 650 步；
  全程头部水平偏差约 1°。
- 伸头姿态下小 pitch 铰点在车体坐标 (−0.030, 0, 0.167)，弹道轴离地约 0.30 m，头部顶面离地 0.341 m；
  缩头后铰点 (−0.147, 0, 0.050)，头部顶面离地 0.223 m。
- 伸头姿态下 ↑ 被固件的缓冲走廊挡住：big 在伸头端点时，小 pitch 的缓冲上界收敛到伸头端点本身，
  只有 ↓ 可用（可下探到 7260 码）。这是固件行为，不是训练室的限制。
- 缩头与伸头到位后，小 pitch 与大 pitch 的码值都回到板级端点（8250 / 12780 与 5191 / 18021）。

## 与固件的一处不一致

`small_upper_at` 在固件实现里用的是**端点斜率** (5191 − 8250) / (18021 − 12780) = −0.5837，
而 `control/tests/recovery_integration_tests.cpp` 第 71 行期望 big = 12783 处上界为 8320 码
（对应标定注释里的拟合斜率 3350 / 6064 = −0.5524）。移植版按实现计算，得 8309.5 码。
两种算法在伸头姿态下都把缓冲上界压到伸头端点附近（8251 与 8260），对训练室行为没有可见差别；
实车以哪一处为准需要固件侧确认。

## 假设与未实现

定义文件的 `assumptions` 逐条记录了假设与验证方法：减速比、折叠方向、云台参考系、
上装质量与转子惯量、云台不做接触求解、隧道净高。

未移植（见 `not_modelled`）：编码器窗口恢复、`reset_pose`、标定各模式、
IMU 世界 yaw 保持与自旋、视觉绝对瞄准、达妙使能握手、yaw 输出轴编码器标定、关节摩擦。

训练室**不伪造**板级标志：`firmware_flags` 全部为 false，
`simulation.bypass_commissioning_gate` 与 `bypass_path_verified_gate` 显式记录被跳过的两道门槛，
并假定三台达妙始终就绪。实车固件在同样标志下会拒绝输出。

## 验收

```sh
.venv-Darwin/bin/python -m unittest tests.test_cross_gimbal -v
.venv-Darwin/bin/python -m unittest tests.test_cross_shooter -v
.venv-Darwin/bin/python -m unittest discover -s tests
```
