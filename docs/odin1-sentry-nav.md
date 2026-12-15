# RMUL UL3 无武装样车的 Odin1 地面导航

仅供本项目的 MuJoCo 教学仿真使用。原型复用标准样车的红方 01 席（`seat=0`），默认关闭。其余座位仍由各自的驾驶员操作。运行只需要 `ul3` 和 `sample`，不需要其他车辆配置、外接设备或 ROS。场地的两条低通道和两侧高台在规划与运行时均禁入。导航仅产生水平行驶和制动指令。

## 在房间里试用

1. 选择 UL 3V3 和「标准样车」，使用默认底盘。选择「红方 01」，松开行驶键和制动键。房主和其他成员遵守同一驾驶席规则。
2. 打开驾驶席菜单，在「红方 01 · 地面导航」下选择模式。驾驶状态栏显示当前模式和状态。菜单中还有本次扫描的有效回波数和到达次数。
3. 按空格制动或点「关闭导航」。方向键位 W/A/S/D、Q/E 或加速键会退出导航并交还手动驾驶。切回手动后，导航的禁区检查不再接管车辆。

| 模式 | 行为 |
| --- | --- |
| 循环巡航 `patrol` | 按世界坐标依次经过 (−4.75, 0.65)、(−4.75, −2.2)、(−2, −2.2) 米，然后循环 |
| 中央驻留 `hold` | 前往地面 `center_pad` 中心 (0, 0)，到达后制动。若被挪出驻留范围则重新规划 |
| 返回补给 `supply` | 用红方 01 的出发点代表补给位置，普通地垫为 (−4.75, 2.72)，CAD 浮雕地垫为 (−4.75, 2.55)。仅驻车，不改变房间资源 |

到达半径为 9 cm，驻留半径为 14 cm。路线只使用固定地点。目的地被占或暂时无路可走时，样车停车等待，最短重试间隔为 0.3 仿真秒。

### WebSocket

沿用房间的 `/ws` 连接和访问控制。发送选席请求，等 `state.cars[0].driver` 与本连接的 `hello.id` 一致后再启用。下面各行分别为选席、启用、续期和关闭示例，按需发送。

```jsonl
{"type":"seat","i":0}
{"type":"navigation","seat":0,"enabled":true,"mode":"hold"}
{"type":"input","f":0,"l":0,"r":0,"boost":false,"brake":false}
{"type":"navigation","seat":0,"enabled":false}
```

网页已有周期性输入。独立本地客户端可每 50 ms 发送一次中性输入。距上次有效输入满 250 ms 即撤销导航，使用房间时钟，不按仿真步计时。可随时发送 `{"type":"input","brake":true}` 制动。旁观者、其他驾驶员和未占本席的房主都不能替本席启停。更换该席底盘、换席、离席、断线、暂停、重置、回放、切换场地或样车、重建地垫、计时模式切换和本局结束都会清除当前导航。网页失焦或进入后台也会关闭导航。恢复现场后须重新启用。

- 适用时，`state.navigation` 包含 `seat`、`enabled`、`mode`、`state`。不符合场地、样车或本席底盘条件时不提供该字段。
- 启用后还包含 `goal`（世界系米）、`waypoint`（从零起）、`arrivals`、`remaining`（路径点数）、`returns`（三视场合计）和 `occupied`（尚未过期的回波栅格数）。
- 状态包括 `off`、`planning`、`driving`、`holding`、`blocked`、`unsafe`、`no_scan`、`stopped`。后三种分别表示地面安全检查未通过、全部无回波、控制实例已失效。回放展示已记录的车辆运动，不执行导航。

## 测距与占用

[原静态点云接口](lidar.md)和两条 HTTP 测距接口保持原有默认行为。只有本地 `Scanner(world, live=True)` 使用当前 UL3 标准样车世界。它复制编译后的模型，按 `body_rootid` 在副本中屏蔽本车及所有轮体。每次读取当前 `qpos`，在独立数据上执行 `mj_fwdPosition` 和 `mj_multiRay`。其他样车、固定几何和房间道具可遮挡射线。扫描应在两个物理步之间进行。实时模式不接受单车快照、场地名或加速静态网格。

```python
from arena.lidar import Scanner
from arena.world import World

world = World("ul3", profile="sample", free=True)
scanner = Scanner(world, "odin1", live=True, noise=False,
                  mount_m=(0, 0, .24), rpy_deg=(0, 0, 0),
                  hfov=120, vfov=90, bottom_deg=-45,
                  min_m=.2, max_m=12, width=40, height=30)
sample = scanner.scan(0, organized=True)
print(sample["origin"], sample["count"], sample["world_xyz"][:2])
```

车体系为 X 前、Y 左、Z 上。安装平移用米，固定 XYZ 轴旋转和视场用度，四元数为 wxyz。角网格使用单元中心。自选宽高与 `native=True` 互斥，每轴最多 512 格，总计最多 43,200 束。实时结果保留原有 `xyz` 和可选 `range_mm`，另有一一对应的 `ray_index`（行优先）、`range_m`（径向米）和 `world_xyz`（世界坐标三元组数组）。每束只保留量程内的首个回波，密集距离图中 0 表示无回波。

原型使用三个共点的虚拟 Odin1 视场，安装偏移 (0, 0, 0.24) m，水平朝向分别为 0°、120°、−120°，便于样车侧移和倒车。每个视场为 120° × 90°、36 × 15 束，量程 0.2 至 30 m。每 50 个物理步（10 Hz）采样，关闭噪声以便复现。三视场布局是仿真假设，单台 Odin1 仍只有一个视场。

## 地图、路径与逐步检查

- [nav_grid.py](../arena/nav_grid.py) 从当前 MuJoCo 固定几何提取世界系包围盒，网格间距 0.1 m。地面标记上限取 25 mm。两个 `*_passage` 即使地面高度很低，也和两个 `*_platform` 一样全域禁入。缺少关键地标时拒绝启用。样车碰撞体的外接半径下限为 0.33 m，静态禁行区额外留出半个栅格对角线和 6 cm，外围代价随距离指数衰减。
- 取高度 0.025 到 0.45 m 的回波更新占用。仅用低回波射线穿过 0.025 到 0.25 m 高度层的部分清空已观测空间，先清后标。未再观测到的占用在 0.6 仿真秒后失效。动态膨胀计入车心和回波的栅格化误差。清空或过期均不能移除静态禁区。
- A* 使用八邻域和欧氏启发式，按行程与栅格代价计费，禁止从两个相邻障碍之间斜切。起终点不合法时返回空路径。新占用阻断路径时重新规划。
- [navigation.py](../arena/navigation.py) 每 20 ms 选取 0.55 m 内、连线全程可通的前视点，降速接近终点。转换到样车本体坐标后，交给既有 `Cart.drive`，保持普通速度档和零转向。不写入位置或速度，不施加竖直驱动。
- 每 2 ms 重新检查车心、离地高度、当前速度和短距离运动方向。高度超出 0.10 至 0.21 m、水平速度超过 0.65 m/s、进入禁区余量或将驶入禁区时制动。仿真还用其他样车的当前外接圆作近距制动检查，弥补稀疏射线和近盲区。此检查只负责停车。所有回波丢失时也停车。
- [nav_session.py](../arena/nav_session.py) 在房间物理线程内管理控制权，退出即丢弃当前路径和临时地图。离线测试可直接调用下例，在线使用应走房间接口。

```python
from arena.navigation import Navigator
from arena.world import STOP, World

world = World("ul3", profile="sample", free=True)
nav = Navigator(world, "hold")
for _ in range(15000):
    world.step([nav.control()] + [STOP] * (len(world.carts) - 1))
    if nav.state == "holding":
        break
print(world.tick, nav.status())
```

## 核对依据

- 只读核对本地 `rm-cboard-control-sentry` 的 `sentry-test` 分支，提交 `a1dd7ec7fb83dfa04a8a0d88410b2ab6d9b6f0db`。仅查阅 `core/chassis/chassis_strategy.h` 与 `adapters/chassis/mecanum_chassis_strategy.c` 的底盘接口。参考工程将归一化车体平移、转动输入与轮组运算分开。本原型只沿用这种分层，正负方向和限速以本项目 [cart.py](../arena/cart.py) 为准，不链接参考工程。
- [MuJoCo 射线 API](https://mujoco.readthedocs.io/en/stable/APIreference/APIfunctions.html#mj-multiray) 说明了运动学更新、几何分组及批量最近交点的语义。这里用私有分组屏蔽整个车体子树，避免只排除根刚体后仍测到自身轮体。
- Nav2 的[传感器与占用更新](https://docs.nav2.org/rolling/configuration_and_development/first_time_robot_setup_guide/sensors/mapping_localization/)和[膨胀层](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/core_servers/costmap_2d/costmap_plugins/inflation/)分别说明了沿射线清除、端点标记和距离衰减代价。本实现另外保留不可清除的地面禁区。
- [Smac 2D](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/planners_plugins/smac/smac_2d/configuring_smac_2d/) 采用带代价的全向 A*。[Regulated Pure Pursuit](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/controller_plugins/configuring_regulated_pp/) 介绍了前视点、接近终点时降速和沿运动方向检查碰撞。原型借鉴这些做法，自行实现平面全向跟随，没有接入 Nav2 插件。

## 更换 CAD 与边界

1. 在 [terrain.py](../arena/terrain.py) 的 `build` 接口替换 UL3 的 MuJoCo 碰撞代理，或给 `World` 提供实现 `spawns` 和 `build` 的本地场地对象。保留米制、Z 向上、`track`、`center_pad`、`red_pad`、双方的 `*_platform` 和完整 `*_passage`。禁区地标应覆盖整片区域。仅换浏览器 GLB 不会改变扫描或碰撞。CAD 浮雕模式还会校验资源摘要和拓扑。
2. 替换样车外形时保留样车自由关节、四个轮体和现有 `Cart` 接口。用匹配外形的碰撞代理，复核安装高度、外接圆、出生点净空及巡航点。底盘质量与悬挂仍按样车模型计算。几何替换测试不代表新车动力学已经校准。
3. 重建 `World`、扫描器和导航器。检查两侧禁区边缘，实测一束已知墙距，重跑测试。地标变化较大时须重新核对固定巡航点、地面阈值与制动余量。

本原型使用仿真真值位姿、已知场地几何及近距车体真值，没有实现 SLAM。保守包围盒可能封闭可通行的窄缝。低密度、遮挡、离散采样和制动惯性可能导致漏测或等待。制动不会撤销外力造成的位移，无法保证其他车辆高速撞入时仍无接触。运行仅限平整 UL3 样车场地，没有跨层路线、跳跃动作或实机接口。

在项目根目录使用项目 Python 3.12 运行 `python -B -m unittest discover -s tests -p 'test_odin1_*.py' -v`。用例覆盖解析距离、车轮排除、遮挡、占用清除和过期、巡航绕行、中央驻留、返程、两侧禁区、扫描间制动、替换碰撞几何、驾驶权、生命周期与本地 WebSocket。原静态兼容性可另跑 `test_lidar.py` 和 `test_depth.py`。
