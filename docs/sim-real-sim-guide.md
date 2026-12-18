# Sim → Real → Sim 跨链路工程指南

本文档说明如何在**其他算法仓库、ROS 2 / C++ 节点、强化学习（RL）训练或实车代码链路**中复用本仿真平台（`field_RL` V1.3+），形成完整的 **Sim（仿真研发验证）→ Real（实车部署采数）→ Sim（实车数据回灌校准与回归）** 闭环。

---

## 1. 总体闭环架构

```text
                       ┌───────────────────────────────────────────┐
                       │         Sim（MuJoCo 500 Hz 数字孪生）        │
                       │  World / Room / RMUL 2027 / 混编六车 / Odin1 │
                       └────────────────────┬──────────────────────┘
                                            │
         ① Sim → Real（算法与配置下发）       │       ② Real → Sim（实车标定与录包回灌）
     ┌──────────────────────────────────────┘       ▲
     │  • 传感器协议：SensorPacket / 外部相机 JSON    │  • 棋盘格实测内参/畸变 → profiles/camera-hikvision.json
     │  • 决策与规划：nav_* / sentry_bt / bt_engine  │  • 实车暗曝光图像 → tools/train_armor_detector.py 重训权重
     │  • 视觉与滤波：armor_vision / Kalman / 弹道   │  • 实车轮速/舵角/摩擦/PID 参数 → local-models & profiles
     │  • 固件控制律：cross_gimbal / cross_shooter   │  • 实车录包/故障片段 → 离线回放与 tests/test_* 回归
     ▼                                              │
┌───────────────────────────────────────────────────┴──────────────────────┐
│                   Real（实车：C 板 / EtherCAT / Jetson / Odin1 / 海康）     │
│      ROS 2 / MVS SDK / Odin1 SDK / 裁判串口 / 下位机 CAN·EtherCAT          │
└──────────────────────────────────────────────────────────────────────────┘
```

---

## 2. 本仓库已解耦的可复用边界（哪些可以直接迁、哪些必须换驱动）

| 链路 | 已解耦、可跨链路直接复用的核心模块 | 上实车必须替换的硬件/驱动桥接层 |
|---|---|---|
| **Odin1 导航与定位** | `arena/nav_packet.py`（SI 单位数据包）、`arena/nav_localization.py`（运动学 + ICP）、`arena/nav_grid.py`（占据建图 + 加权 A*）、`arena/nav_motion.py`（动态障碍预测）、`arena/navigation.py`（状态机与脱困） | 替换 `arena/lidar.py` & `arena/nav_adapter.py`：接入真实 Odin1 SDK 点云、实车电机编码器/陀螺仪、异步时间戳；将输出五元组 `(f,l,r,boost,brake)` 换算为标准 `Twist (vx, vy, wz)`；斜坡/强冲撞场景建议升级 3D FAST-LIO / Point-LIO |
| **自主决策行为树** | `arena/bt_engine.py`（零依赖 BT 引擎）、`arena/sentry_bt.py`（`ReactiveFallback` 优先级抢占 + `SentryBlackboard`） | 替换 `SentryBlackboard.observe()` 数据源为真实裁判系统串口协议（血量、弹量、金币、控区/RFID 状态） |
| **装甲板视觉与卡尔曼** | `arena/camera_config.py`（外部 JSON 加载）、`arena/armor_vision.py`（针孔/畸变数学 + 纯 NumPy 灯条/MLP 推理 + 6 状态匀速卡尔曼）、`tools/train_armor_detector.py` | 替换 `mj.Renderer` 为海康 MVS SDK / V4L2 采图；用实测棋盘格标定覆盖 `profiles/camera-hikvision.json`；用「云台 IMU + 编码器 + 手眼外参 TF」替代 `data.cam_xpos / cam_xmat`；高速小陀螺建议升级整车旋转 EKF |
| **云台/发射/打符控制** | `arena/cross_gimbal.py`、`arena/cross_shooter.py`、`arena/sentry_gimbal.py`、`arena/sentry_engage.py`（17mm 重力/阻力提前量）、`arena/cross_vision.py` 后半段 `InfantryAim` 协议 | 能量机关前端 `cross_vision.py` 需替换为真实相机 R 标/扇叶检测 + 正弦速度拟合；下位机控制量通过 CAN / EtherCAT / C 板串口发送 |
| **CAD 与一键部署** | `arena/cad_package.py`、`arena/flash.py`、`arena/rooms.py`、`tools/build_sentry.py` | 新车 STEP CAD 可先导出为仿真模型验证重心/轮荷/悬架与导航，再刷写实车配置 |

---

## 3. 在其他链路中接入 `field_RL` 的 3 种标准方式

### 方式 A：外部配置热替换（零改代码，适合 Real → Sim 校准与模型迭代）
直接通过环境变量把实车标定和重训模型注入仿真，验证与回放完全无需修改仓库源码：

```sh
# 1. 替换海康实测相机标定（内参、畸变、帧率、延迟、外参、噪声）
export RM_CAMERA_CONFIG=/path/to/real-hikvision-calib.json

# 2. 替换装甲板检测器阈值/几何/卡尔曼参数（如切换新版装甲板尺寸）
export RM_ARMOR_CONFIG=/path/to/custom-armor-detector.json

# 3. 替换实车数据微调/重训后的外部模型权重
export RM_ARMOR_MODEL=/path/to/real-finetuned-weights.npz
```

- 相机标定模板见 [profiles/camera-hikvision.json](file:///Users/jin/Documents/ChatGPT/Infantry/filed_RL/profiles/camera-hikvision.json)（实测后将 `calibrated` 改为 `true`，填入真实 `fx, fy, cx, cy, k1..k3, latency_ms, mounts`）。
- 检测器配置模板见 [profiles/armor-detector.json](file:///Users/jin/Documents/ChatGPT/Infantry/filed_RL/profiles/armor-detector.json)，重训脚本见 [tools/train_armor_detector.py](file:///Users/jin/Documents/ChatGPT/Infantry/filed_RL/tools/train_armor_detector.py)。

### 方式 B：Python 直接导入（适合 RL 训练、批量离线对抗、算法单元测试）
在任意 Python 训练/验证链路中直接驱动 MuJoCo 500 Hz 环境或独立模块：

```python
from arena.world import World, STOP
from arena.nav_adapter import NavigationSensors
from arena.navigation import Navigator
from arena.armor_vision import ArmorVisionSystem

# 1. 构建正式 RMUL 2027 混编赛场（或 free=True 自由训练）
world = World('ul3', profile='mixed', free=False)
sensors = NavigationSensors(world)
nav = Navigator()
nav.enable('center')

# 2. 零真值纯相机视觉 + 卡尔曼追踪（自动读取 RM_CAMERA_CONFIG / RM_ARMOR_MODEL）
vision = ArmorVisionSystem(world.model, seat=0, team=world.teams[0], profile='sentry')

try:
    for _ in range(2500):  # 5 秒仿真
        packet = sensors.read(world)          # 仅含轮速/舵角/陀螺/Odin1局部点云
        move = nav.control(packet)            # 纯导航底盘五元组
        track = vision.update(world.data, packet.t)  # 纯 RGB + 卡尔曼状态估计
        world.step([move] + [STOP] * (len(world.carts) - 1))
finally:
    vision.close()
```

自定义策略注入（无需改 `Room`）：
- `Room(..., engagement_policy=MyPolicy())` — 替换哨兵自主决策接敌插件；
- `Room(..., assist_hook=my_assist_fn)` — 替换任意带云台席位的 `J` 键辅助控制钩子。

### 方式 C：WebSocket 跨语言桥接（适合 ROS 2 / C++ / 独立决策进程零侵入接入）
任何语言（C++ / ROS 2 / Rust / Node / Python）只需连接运行中的仿真室 `/ws?key=<lan.key>`，即可作为一个真实席位接入在线训练室并与人类操作手同场联调：

1. **连接地址**：`ws://<host>:8765/ws?key=<lan.key>`（可用 `python3 tools/room_link.py` 一键获取主机与密钥）。
2. **订阅状态帧**：服务端以 ~60 Hz 推送 `type: "state"` JSON，包含每席位 `p, q, v, w, imu, drive, referee, armorVision, navigation, zones, scores`。
3. **发送控制指令**：
   - 选席：`{"type": "seat", "i": 0}`
   - 底盘/云台/发射控制（建议 ≥ 10 Hz 保活，超时 250 ms 自动安全制动）：
     ```json
     {"type": "input", "f": 0.5, "l": 0.0, "r": 0.0, "boost": false, "brake": false,
      "feed": false, "fire": false, "yaw": 0.0, "pitch": 0.0, "yaw_step": 0.0, "pitch_step": 0.0,
      "frame": "chassis"}
     ```
   - 开关自主决策：`{"type": "navigation", "seat": 0, "enabled": true, "mode": "autonomous"}`
   - 开关视觉模型/辅瞄：`{"type": "armorVision", "enabled": true}` / `{"type": "armorAssist", "enabled": true}`
   - 正赛经济指令：`{"type": "buyAmmo"}` / `{"type": "buyRevive"}`

---

## 4. Real → Sim 实车数据回灌标准工作流（4 步闭环）

1. **实车标定回灌（消除几何与时序 Gap）**：
   - 在实车上完成海康相机棋盘格标定、测量端到端采图到下发的真实 `latency_ms`、统计像素与测距标准差 `pixel_std / range_std_m`，写入外部 `camera-hikvision.json`；
   - 测量实车底盘编码器偏置、轮子打滑与最高加速度，写入车型配置或仿真噪声项。
2. **实车视觉样本回灌（消除视觉域 Gap）**：
   - 采集实车暗曝光比赛画面中的真实装甲板正样本与场馆反光/灯光硬负样本；
   - 将真实图像裁剪补丁并入 `tools/train_armor_detector.py` 进行合成+实拍联合微调，导出新的 `.npz` 权重，再通过 `RM_ARMOR_MODEL` 回灌到仿真中跑 `tests/test_armor_vision.py` 与 `tests/test_universal_aim_and_rune.py` 验收。
3. **实车故障与录包回灌（离线复现与回归）**：
   - 将实车出现的卡死、丢定位或误识别片段转换为 `SensorPacket` 序列或仿真出生场景，加入 `tests/test_odin1_trajectory.py` / `tests/test_sentry_adversarial.py`；
   - 每次修改算法先在仿真跑完零作弊审计（`test_odin1_zero_cheat.py`、`test_armor_vision_zero_cheat.py`）和性能基准（`tools/perf_ticks.py`），确保 500 Hz 物理与零退化后再上实车。
4. **实车二次部署验证**：
   - 确认仿真指标达标后，把同一套参数、权重与上层决策代码部署回实车，重复下一轮 Real → Sim 迭代。
