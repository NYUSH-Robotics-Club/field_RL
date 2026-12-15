# RMUL UL3 标准样车与哨兵的 Odin1 地面导航

仅供本项目的 MuJoCo 教学仿真使用。标准样车（`sample`）和哨兵（`sentry`）均可在 `ul3` 使用红方 01 席（`seat=0`）的地面导航，默认关闭。其余座位仍由各自的驾驶员操作。哨兵使用随附的 CAD 模型与四轮底盘。运行无需外接设备或 ROS。场地的两条低通道和两侧高台在规划与运行时均禁入。默认导航仅产生底盘指令。

## 在房间里试用

1. 选择 UL 3V3 和「标准样车」或「哨兵」，使用默认底盘。选择「红方 01」，松开行驶键和制动键。房主和其他成员遵守同一驾驶席规则。
2. 按 C 打开驾驶席菜单，在「红方 01 · Odin1 地面导航」下选择模式，点「启用」。运行中可选择其他模式并点「切换」。驾驶状态栏显示当前模式和状态。菜单中还有本次扫描的有效回波数和到达次数。
3. 按空格制动或点「关闭导航」。方向键位 W/A/S/D、Q/E 或加速键会退出导航并交还手动驾驶。切回手动后，导航的禁区检查不再接管车辆。

| 模式 | 行为 |
| --- | --- |
| 循环巡航 `patrol` | 按世界坐标依次经过 (−4.75, 0.65)、(−4.75, −2.2)、(−2, −2.2) 米，然后循环 |
| 中央驻留 `center`（兼容 `hold`） | 前往地面 `center_pad` 中心 (0, 0)，到达后制动。若被挪出驻留范围则重新规划 |
| 返回补给 `supply` | 用红方 01 的出发点代表补给位置，普通地垫为 (−4.75, 2.72)，CAD 浮雕地垫为 (−4.75, 2.55)。带裁判系统的车辆在区内按补给规则恢复 |
| 自主决策 (BT) `autonomous` | 仅限带裁判系统的哨兵。按[行为树与补给规则](sentry-autonomous-decision.md)在补给、争夺中央区和巡逻间切换 |

标准样车的到达半径为 5 cm，哨兵为 2.2 cm。两者的驻留半径均为 14 cm。路线只使用固定地点。目的地被占或暂时无路可走时，样车停车等待，最短重试间隔为 0.3 仿真秒。

### WebSocket

沿用房间的 `/ws` 连接和访问控制。网页为标准样车发送 `hold`，为哨兵发送 `center`。两种名称指向同一目标，状态包保留请求中的小写模式名。发送选席请求，等 `state.cars[0].driver` 与本连接的 `hello.id` 一致后再启用。下面各行分别为选席、启用、续期和关闭示例，按需发送。

```jsonl
{"type":"seat","i":0}
{"type":"navigation","seat":0,"enabled":true,"mode":"hold"}
{"type":"input","f":0,"l":0,"r":0,"boost":false,"brake":false}
{"type":"navigation","seat":0,"enabled":false}
```

网页已有周期性输入。独立本地客户端可每 50 ms 发送一次中性输入。距上次有效输入满 250 ms 即撤销导航，使用房间时钟，不按仿真步计时。可随时发送 `{"type":"input","brake":true}` 制动。旁观者、其他驾驶员和未占本席的房主都不能替本席启停。更换该席底盘、换席、离席、断线、暂停、重置、回放、切换场地或样车、重建地垫、计时模式切换和本局结束都会清除当前导航。网页失焦或进入后台也会关闭导航。恢复现场后须重新启用。

- 适用时，`state.navigation` 包含 `seat`、`enabled`、`mode`、`state`。不符合场地、样车或本席底盘条件时不提供该字段。
- 启用后还包含 `goal`（世界系米）、`waypoint`（从零起）、`arrivals`、`remaining`（路径点数）、`returns`（单台 Odin1 最近一帧的有效回波数）和 `occupied`（尚未过期的回波栅格数）。
- 状态包括 `off`、`planning`、`driving`、`holding`、`blocked`、`unsafe`、`no_scan`、`stopped`。后三种分别表示地面安全检查未通过、全部无回波、控制实例已失效。自主模式额外使用 `inactive` 表示本车阵亡。回放展示已记录的车辆运动，不执行导航。

## 测距与占用

[原静态点云接口](lidar.md)和两条 HTTP 测距接口保持原有默认行为。本地 `Scanner(world, live=True)` 使用当前 UL3 标准样车或哨兵世界。它复制编译后的模型，按 `body_rootid` 在副本中屏蔽本车及所有轮体。每次读取当前 `qpos`，在独立数据上执行 `mj_fwdPosition` 和 `mj_multiRay`。其他样车、固定几何和房间道具可遮挡射线。扫描应在两个物理步之间进行。实时模式不接受单车快照、场地名或加速静态网格。

```python
from arena.lidar import Scanner
from arena.world import World

world = World("ul3", profile="sample", free=True)
scanner = Scanner(world, "odin1", live=True, native=True, noise=False)
sample = scanner.scan(0, organized=True)
print(sample["origin"], sample["count"], sample["world_xyz"][:2])
```

车体系为 X 前、Y 左、Z 上。安装平移用米，固定 XYZ 轴旋转和视场用度，四元数为 wxyz。角网格使用单元中心。自选宽高与 `native=True` 互斥，每轴最多 512 格，总计最多 43,200 束。实时结果保留原有 `xyz` 和可选 `range_mm`，另有一一对应的 `ray_index`（行优先）、`range_m`（径向米）和 `world_xyz`（世界坐标三元组数组）。每束只保留量程内的首个回波，密集距离图中 0 表示无回波。

导航使用一台固定在车体上的 Odin1。侧移或倒车时，视场随车体朝向保持不变，不补采侧面和后方。

- 标准样车沿用[样车配置](../profiles/lidar/odin1.json)，相对车体原点前移 0.185 m、上移 0.24 m，三个安装角均为 0°。
- 哨兵从 [CAD 模型定义](../local-models/sentry-model.json) 的 `odin1.mount_m` 和 `odin1.rpy_deg` 读取安装位姿。当前安装点约为 (0.11845, −0.06477, 0.24017) m，偏航角约为 −28.67°。该位姿按固定载荷的导出姿态估算。

[留形科技 Odin1 技术参数](https://www.manifoldtech.cn/products/odin1/)列出 240 × 180 深度分辨率、120° × 90° 视场、双轴 0.5° 角分辨率和最高 15 FPS。仿真采用 0.2 m 近限和厂家在 10% 反射率、照度低于 500 lux 条件下给出的 30 m 远限。每帧发出 43,200 束，按仿真时钟以 15 Hz 采样，500 Hz 物理循环中相邻帧相隔 33 或 34 步。使用等角单元中心，关闭噪声以便复现。没有模拟物体反射率和光照。

导航内部使用 `scanner.scan(0, for_mapping=True)`，直接交给地图 NumPy 数组 `ray_index` 和 `world_xyz`，省去逐点 JSON 转换。该选项只适用于实时扫描，不能与 `organized=True` 同用。

## 地图、路径与逐步检查

- [nav_grid.py](../arena/nav_grid.py) 从当前 MuJoCo 固定几何提取世界系包围盒，网格间距 0.1 m。地面标记上限取 25 mm。两个 `*_passage` 即使地面高度很低，也和两个 `*_platform` 一样全域禁入。缺少关键地标时拒绝启用。静态禁行区在车身外接半径之外留出半个栅格对角线，再加制动与转向余量。标准样车从碰撞体计算外接半径（至少 0.33 m），另留 6 cm。哨兵读取 `envelope.conservative.radius_m`（约 0.3607023 m），覆盖轮组转向范围和上部载荷，另留 10 cm。外围代价随距离指数衰减。
- 先清后标。清空已观测空间时，在原始网格中每 6 × 6 束抽取一束，只沿低回波射线穿过 0.025 至 0.25 m 高度层的部分清空。标记占用时使用全分辨率下不低于 0.025 m 的回波，标准样车的高度上限为 0.45 m，哨兵为 CAD 整车高度加 0.025 m。未再观测到的占用在 0.6 仿真秒后失效。清空或过期均不能移除静态禁区。
- 动态膨胀计入车心和回波的栅格化误差。标准样车沿用两个半对角线的误差上界。哨兵计算两个方格之间的最短距离，要求超过外接半径加 3 cm。这样即使相邻车位均被占用，补给点前的通路也不会因方格外接圆过大而被误判为阻塞。
- 其他出发位附近的通行代价略高，便于离开相邻车位时预留转弯空间。该代价只取自场地的固定出发点，车位即使空置也保持可通且代价不变。
- A* 使用八邻域和欧氏启发式，按行程与栅格代价计费，禁止从两个相邻障碍之间斜切。起终点不合法时返回空路径。新占用阻断路径时重新规划。
- [navigation.py](../arena/navigation.py) 每 20 ms 检查接下来的六个路径点。若样车抄近路绕过折角，推进到已进入 15 cm 范围的最靠后路径点，移除此前绕过的旧点，保留最终目的地。再选取 0.32 m 内、连线全程可通的前视点，降速接近终点。转换到车体坐标后交给 `Cart.drive` 或 `SentryCart.drive`，保持普通速度档。固定路线模式使用零偏航指令，自主模式撤退受击时可请求底盘旋转。哨兵普通档速度上限为样车的两倍，导航平移输入按速度上限之比减半，两种车的目标速度均不超过 0.414 m/s。手动驾驶不受此缩放影响。不写入位置或速度，不施加竖直驱动。
- 每 2 ms 重新检查车心、离地高度、当前速度和短距离运动方向。高度超出 0.10 至 0.21 m、水平速度超过 0.65 m/s、进入禁区余量或将驶入禁区时制动。固定路线模式还用其他样车的当前外接圆作近距制动检查，弥补稀疏射线和近盲区。自主模式只用 Odin1 回波判断动态障碍。所有回波丢失时也停车。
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

- RoboMaster 开源项目[深圳北理莫斯科大学北极熊战队 2025 导航架构](https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_sentry_nav/blob/main/README_en.md)将 Nav2 全局路径规划与[全向底盘路径跟随](https://github.com/SMBU-PolarBear-Robotics-Team/pb_omni_pid_pursuit_controller)分开。这里只核对底盘导航的分层思路。样车分别用 `GroundMap.plan` 和 `Navigator._follow` 实现这两层，未引入该项目的代码或运行依赖。
- 只读核对本地 `rm-cboard-control-sentry` 的 `sentry-test` 分支，提交 `a1dd7ec7fb83dfa04a8a0d88410b2ab6d9b6f0db`。核对了 `core/chassis/chassis_strategy.h`、`application/chassis/sentry_controller.c` 和 `adapters/chassis/mecanum_chassis_strategy.c` 的底盘约定。参考工程将归一化车体平移、转动输入与轮组运算分开。哨兵沿用这种分层及舵轮短转向、轮速反向的约定，正负方向和限速以本项目 [cart.py](../arena/cart.py) 和 [sentry.py](../arena/sentry.py) 为准，不链接参考工程。
- [MuJoCo 射线 API](https://mujoco.readthedocs.io/en/stable/APIreference/APIfunctions.html#mj-multiray) 说明了运动学更新、几何分组及批量最近交点的语义。这里用私有分组屏蔽整个车体子树，避免只排除根刚体后仍测到自身轮体。
- Nav2 的[传感器与占用更新](https://docs.nav2.org/rolling/configuration_and_development/first_time_robot_setup_guide/sensors/mapping_localization/)和[膨胀层](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/core_servers/costmap_2d/costmap_plugins/inflation/)分别说明了沿射线清除、端点标记和距离衰减代价。本实现另外保留不可清除的地面禁区。
- [Smac 2D](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/planners_plugins/smac/smac_2d/configuring_smac_2d/) 采用带代价的全向 A*。[Regulated Pure Pursuit](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/controller_plugins/configuring_regulated_pp/) 介绍了前视点、接近终点时降速和沿运动方向检查碰撞。原型借鉴这些做法，自行实现平面全向跟随，没有接入 Nav2 插件。

## 更换 CAD 与边界

1. 在 [terrain.py](../arena/terrain.py) 的 `build` 接口替换 UL3 的 MuJoCo 碰撞代理，或给 `World` 提供实现 `spawns` 和 `build` 的本地场地对象。保留米制、Z 向上、`track`、`center_pad`、`red_pad`、双方的 `*_platform` 和完整 `*_passage`。禁区地标应覆盖整片区域。仅换浏览器 GLB 不会改变扫描或碰撞。CAD 浮雕模式还会校验资源摘要和拓扑。
2. 替换样车外形时保留样车自由关节、四个轮体和现有 `Cart` 接口。用匹配外形的碰撞代理，复核安装高度、外接圆、出生点净空及巡航点。底盘质量与悬挂仍按样车模型计算。几何替换测试不代表新车动力学已经校准。
3. 重建 `World`、扫描器和导航器。检查两侧禁区边缘，实测一束已知墙距，重跑测试。地标变化较大时须重新核对固定巡航点、地面阈值与制动余量。

本原型使用仿真真值位姿、已知场地几何及近距车体真值，没有实现 SLAM。保守包围盒可能封闭可通行的窄缝。单传感器视场有盲区，盲区内的新障碍可能只触发近距停车，无法立即绕行。制动不会撤销外力造成的位移，无法保证其他车辆高速撞入时仍无接触。运行仅限 UL3 普通地垫和 CAD 浮雕地垫的地面路线，没有跨层路线、跳跃动作或实机接口。

在项目根目录使用项目 Python 3.12 运行 `python -B -m unittest discover -s tests -p 'test_odin1_*.py' -v`。另跑 `python -B -m unittest discover -s tests -p 'test_sentry*.py' -v` 检查哨兵。用例覆盖解析距离、车轮排除、遮挡、占用清除和过期、巡航绕行、中央驻留、返程、两侧禁区、扫描间制动、替换碰撞几何、驾驶权、生命周期与本地 WebSocket。原静态兼容性可另跑 `test_lidar.py` 和 `test_depth.py`。

单传感器回归检查实际扫描次数、安装位姿、角网格和采样时刻。临时障碍回归在原比例 UL3 上执行 `hold`，第 1800 步把 4 号席移至 (−4.7, −0.1)，第 4100 步恢复到 (5.55, −2.72)。检查样车与其他车无接触、全程避开静态禁区并最终驻留中央。另有独立用例复现 (−5.40, 0.50) 附近连续绕过旧路径点的情况。

[哨兵回归](../tests/test_sentry_nav.py)在两种地垫上通过房间的 `NavigationSlot` 驱动六车物理场景。红方 01 从出生点驶向中央，返回两辆相邻车之间的补给点，再完成三个巡航点并回到首点。每个物理步独立检查车身外接圆与双方通道、高台的距离，并要求所有接触均发生在轮胎与地面之间。另测传感器安装位姿、驻留别名、驾驶员接管、续期超时和补给点附近的占用判定。
