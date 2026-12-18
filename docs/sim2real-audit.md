# field_RL V1.2 实车与仿真的工程边界

审计基线为 `06a3abf`，应用版本 1.2.0。以下结论来自仓库内的代码、配置、随库二进制与测试。没有接入实车、厂商 SDK 或现场裁判系统。新增的仿真刷写与通用 CAD 入口单列，见[实施计划](sim2real-workflow-plan.md)、[VS Code 工作流](../deploy/vscode/README.md)和[标注规范](cad-annotation-spec.md)。

## 1. 先决定哪些东西可以带上车

| 工程问题 | 审计结论 | 交付给实车组的内容 |
|---|---|---|
| 底盘控制程序能复用到哪一层？ | 独立 C/C++ 运动计算最接近可直接复用。现有 WASM 接口输出车体速度，原生库适配特定桌面 ABI。两者都缺板级启动、总线和设备生命周期。 | 受审源码、输入输出约定、轮序与单位、同输入对照数据。按目标架构重编并接入真实反馈。 |
| 导航、行为树、云台与电机控制能否移植？ | 可移植算法和状态机。Python 对象中混有仿真时钟、理想测量和房间管理。 | 纯算法层、参数来源与故障用例。替换传感器、时钟、裁判消息和执行器适配层。 |
| 视觉需要补什么？ | **装甲有 RGB 检测和单目标跟踪，默认海康参数尚未实测。UC 能量机关直接查询仿真几何，缺真实图像感知前端。** 浏览器还存在独立的标定板预览。 | 先按[视觉清单](#4-实车视觉交付清单)建立采集、标定、同步、数据集、推理、失效保护和日志回放，再分别验收三条链路。 |
| 仿真刷写成功代表什么？ | 房间接受了席位版本。浏览器程序能否运行、仿真能否稳定、实车能否发布是三个分别验证的结果。 | 记录源码提交、包和标定散列、控制器入口、机械差异、实测残差。真机发布与回退由板级工具独立完成。 |

以下表格使用四种标记，混合模块逐项拆分。

- **仿真** 表示 Real→Sim 的环境、被控对象、合成观测或桌面工具。这些实现留在仿真端，禁止把其真值和输出作为实车的测量、使能或裁判依据。
- **直用** 表示相同 ABI 下可复用的制品，或可以直接参与目标工程编译的独立 C/C++ 源码。表中注明适用平台。
- **移植** 表示 Sim→Real 的算法、状态机或消息语义。可先在机载进程接真实 I/O，再按实时预算决定是否转 C++、ROS 2 节点或嵌入式任务。
- **重标** 表示值依赖具体车、传感器、采集模式或场馆。即使算法原样保留，也要用实测数据重新确认。

## 2. 分模块审计

### 2.1 物理、比赛与房间

| 路径 | 分类 | 代码依据、用途与替换边界 |
|---|---|---|
| `arena/terrain.py`、`fields/` | 仿真 | UL1、UL3、UC 的出生位、地表、碰撞代理和场地网格构成已知场景。展示网格与接触几何可以不同。实车导航应从观测建图，禁止把碰撞网格注入在线感知。 |
| `arena/world.py`、`arena/ball.py` | 仿真 | `World` 组装车队与 MuJoCo 模型，按 0.002 s 步进，处理碰撞、功率估算、重置及练习球。500 Hz 是仿真目标频率。设备反馈、能量计和实时调度由实机提供。 |
| `arena/cart.py` | 仿真、移植、重标 | 样车用四角滑动悬挂、球形接触和 45° 驱动轴近似全向轮。可复用速度映射、斜坡和限幅思路。地面附着、滚阻、轮径、滑移和轮端力矩均须测量。 |
| `arena/cross.py`、`arena/sentry.py` | 仿真、移植、重标 | CAD 刚体、碰撞盒、关节、虚拟执行器、弹链和弹丸留在 MuJoCo。提取全向或混合舵轮的运动学和控制接口。用编码器和 IMU 替换 `actuator_velocity`、`qvel` 等反馈。 |
| `arena/league.py`、`arena/rmul.py`、`arena/cross_referee.py` | 仿真 | 训练室时钟、控区、经济、角色、热量、碰撞判伤与结算使用场内事件及全局状态。实机消费获准的裁判消息，缺失字段保持未知，禁止自行推算裁判授权。 |
| `arena/rune.py` | 仿真 | `PowerRune` 维护转子相位、双面灯态、活动板和命中，`rune_display` 还提供装饰序列。只有仿真器知道其精确时钟和未来几何。 |
| `arena/session.py`、`server.py` | 仿真 | `Room` 管席位、输入队列、暂停、导航租约、视觉订阅、状态发布与录像。aiohttp 提供 HTTP、WebSocket、Host、Origin、peer 和房间密钥检查。房间准入权限不能替代板级控制授权。 |
| `arena/feeds.py` | 仿真 | `/render` 发布场景，`/api/camera-profile` 发布预览参数，静态扫描的 JSON 或深度响应头含 `truth.p/q`。这些接口仅用于展示和评估，禁止回流给定位、识别或控制。 |
| `arena/__init__.py` | 工程入口 | 基线为空包标识。运行入口在 `server.py`，物理和传感器均由具体模块实例化。 |

### 2.2 底盘、云台与控制制品

| 路径 | 分类 | 可复用部分与现实约束 |
|---|---|---|
| `profiles/control/drive.h`、`team.cpp`、`comfort.cpp` | 直用、重标 | C++ 的 `update(Input)` 接收 dt、标量车速、偏航角速度、归一化前左转向及加速和制动位，输出 m/s、m/s、rad/s。复用计算时替换 WASM 导出包装，按实例隔离历史状态并校核采样周期。 |
| `profiles/control/cboard.cpp`、`cboard_nyush.cpp`、`cboard/sim_drive.h`、`cb_demo.h`、`nyush_omni.h`、`cboard/freestanding/math.h` 和 `string.h` | 直用、仿真 | 纯回调、输入校验和演示策略可重编。NYUSH 适配器还需独立上游 C 源文件。浏览器传入的反馈年龄为零，简化头文件与演示回调不具备板卡驱动功能。 |
| `profiles/control/ethercat.cpp`、`ethercat/cycle.h` | 直用、仿真 | 纯运动回调和超时用例可复用。时钟、反馈和周期均为软件构造，真实主站配置、周期同步、过程数据映射与掉站恢复需另接。 |
| `web/team.wasm`、`web/comfort.wasm`、`profiles/demo.rmcar.json`、`cboard.rmcar.json`、`ethercat.rmcar.json`、`web/drive-worker.js` | 直用，仅匹配的 WASM 宿主 | `rm.car.v1` 带底盘参数和 Base64 模块。独立 Worker 要求 `abi() == 1`、无宿主导入、模块至多 256 KiB，调用 `step/forward/left/ccw`。MCU 启动镜像、板级链接脚本与驱动不在包内。 |
| `arena/cross_native.py`、`local-models/cross-motion-*.dylib` 和 `*.so` | 直用，仅匹配的原生 ABI | `new_controller()` 仅在 Darwin arm64 或 Linux x86_64 的匹配进程内按固定文件及 SHA-256 加载 `cross_drive_v1`，失败退回 Python。Linux ARM、MCU 需重新构建并做数值对照。不要把房间上传当作原生动态库入口。 |
| `arena/cross_motion.py` | 移植、仿真、重标 | `CrossMotion` 的速度斜坡、轮速解算和通道映射可以移植。减速比、速度误差到电流与轮端 N·m 的近似属于仿真。核对转子侧与输出侧，避免重复乘减速比。 |
| `arena/cross_gimbal.py`、`local-models/cross-gimbal.json` | 移植、重标 | `AxisController`、`PosturePlanner`、双俯仰联动包络与故障状态可对照上游控制律。减速比含推断值。实测编码器零位、方向、机械限位、重力项和全过程净空。见下方放行条件。 |
| `arena/sentry_gimbal.py` | 移植、重标 | 哨兵连续 yaw 与有界 pitch 的目标、反馈和限幅可分离。确认角度环绕、方向、安装轴和真实反馈时效。不可直接套用过洞三轴标定。 |
| `arena/cross_shooter.py`、`local-models/cross-shooter.json` | 移植、重标 | PID、目标斜坡、反馈失效归零与 `monitoring → reversing → blocked` 故障恢复可做固件一致性基准。复核电调单位、反馈周期和故障联锁。JSON 中的几何、弹丸与判伤定义留在仿真。 |
| `profiles/sample.json`、`heavy.json`、`sample-chassis.json`、`import-example.json`、`profiles/README.md` | 仿真、重标 | 前两者定义簧上质量及单角弹簧和阻尼。导航标定另列车高、轮径、增益和限速。导入样例还含加速度与扭矩上限。修改限速不会改变源程序本身的速度目标。 |
| `profiles/cross-assembly.json`、`cross-materials.json`、`local-models/geometry/`、`cross-definition/`、`cross-turret-assembly.json`、两车的 `*-model.json`、`*-budget.json`、`sentry-upper-geometry.json` 与 GLB | 仿真、重标 | CAD 实例、分组、材料密度、质量预算、包络、上装和传感器几何支持建模。每项区分图纸、推断和称重。GLB 展示节点、碰撞体和质量分布须分别核验。 |

**实机放行的两个常见误判**

1. [过洞云台定义](../local-models/cross-gimbal.json)的 `firmware_flags` 中，`commissioned`、`gravity_calibrated`、`path_verified`、`dm_mit_verified` 均为 false。仿真明确跳过两道校验并假设就绪。应保留实车联锁，逐项由实测记录确认，禁止复制仿真旁路。
2. 样车轮序为 FL、FR、RL、RR，过洞输出为 RF、LF、LR、RR，哨兵与通用 CAD 为 FR、FL、RL、RR。车体采用 FLU，X 前、Y 左、Z 上。接线表按物理角点绑定通道，逐轮校核正方向、转速量纲和减速侧。样车的 14 kg 仅是簧上质量，加四轮后为 16.2 kg。

### 2.3 激光雷达、导航和决策

| 路径 | 分类 | 输入边界及上车缺口 |
|---|---|---|
| `arena/lidar.py`、`arena/fast_depth.py`、`profiles/lidar/odin1.json`、`odin1-lite.json`、`mid360.json` | 仿真、重标 | MuJoCo 射线与可选 Embree 静态求交依赖已知场景和传感器位姿。导航用 Odin1 原生 240×180、15 Hz，本车实时扫描关闭合成噪声。实机换为驱动点云，验证安装位姿、时戳、盲区、无效值、反射与运动畸变。 |
| `arena/nav_adapter.py`、`arena/nav_packet.py` | 仿真适配、可移植数据契约 | `NavigationSensors.read` 是红方 01 观测入口。输出 `SensorPacket`，含时钟、轮速、陀螺、安装位、局部点云、开局一次放置、公开赛况、标定和可选舵角及角速。无新扫描时 `xyz=None`。实车另建适配器，不向下游传 `World`。 |
| `arena/nav_localization.py` | 移植、重标 | 编码器和陀螺预测、混合轮速度拟合、地面校平、扫描与局部地图配准。验证陀螺漂移、打滑、舵轴偏置、初始位姿与退化工况。 |
| `arena/nav_grid.py` | 移植、重标 | 空白高程证据图、障碍膨胀和加权 A*。复核 0.10 m 栅格、越障门限、车体足迹和未观测区域策略。 |
| `arena/nav_motion.py`、`arena/navigation.py` | 移植、重标 | 点簇短时跟踪、交叉风险、进度监测、局部避障、跟踪与恢复。实测延迟、减速度、制动距离，验证扫描中断、定位跳变与人工接管。公共目标和开局放置需合法来源。 |
| `arena/bt_engine.py`、`arena/sentry_bt.py` | 移植 | 同步树、外部时钟、反应式优先级和撤退滞回可移植。`SentryBlackboard.observe` 读取房间裁判，须替换为带有效期的本机状态、定位与真实裁判数据。 |
| `arena/nav_session.py` | 仿真、移植 | `NavigationSlot` 管一局的观察者、人工优先和驾驶租约。`SentryDriver` 协调树与导航。实机保留单一控制权仲裁，换掉连接、暂停和回放语义。 |

基线导航只允许 UL3 首席为标准样车或哨兵且该席没有自定义车辆覆盖，并从第零步起跟踪。导入车能行驶不代表自动获得导航资格。[导航 AST 测试](../tests/test_odin1_zero_cheat.py)约束整个依赖闭包、适配器表达式和固定席位。诊断真值、CAD 地图、录像中的车辆位姿都只能给独立评估器使用。

### 2.4 工具、Web 和部署

| 路径 | 分类 | 工程用途 |
|---|---|---|
| `tools/cad_extract5.py`、`build_cross.py`、`deploy_cross_definition.py`、`turret_assembly.py`、`build_sentry.py`、`preview_sentry.py` | Real→Sim 离线工具 | 固定装配体抽取、分组、质量预算、网格和上装校验。输出供建模和复核，源 STEP 与生产物料档案独立保存。 |
| `tools/build_fields.py`、`scene.py` | Real→Sim 离线工具 | 场地网格构建、参考资产校验与缓存。不可将场地真值导出成在线导航捷径。 |
| `tools/build_drive.py`、`pack_vehicle.py`、`build_cross_native.py` | 开发机工具 | 编译可信运动源码、封装 WASM 和生成固定原生库。编译成功后仍需加载与数值检查。 |
| `tools/drive_check.py`、`compare_input.py`、`native_motion_check.py`、`cross_motion_oracle.py`、`verify_upstream_firmware.py` | 双向对照 | 分别测样车轨迹、按键表达式、独立策略、过洞运动和上游控制律。部分需要本地上游源码。轨迹检查、128 种按键自检、实物台架是不同的证据。 |
| `tools/train_armor_detector.py`、`train_sentry_adversarial.py` | 仿真训练、评估 | 前者生成合成 RGB 并训练分类器，后者用脚本对手与独立评估器做有限参数搜索。不能把评估器权限交给在线策略。 |
| `tools/preflight.py`、`host_info.py`、`load_test.py`、`room_check.py`、`check_linux.sh`、`check_live_ui.py` | 测试工具 | 主机、离屏图形、世界吞吐、多人网络与浏览器验收。`room_check` 会改变场地，应使用独立空房间。 |
| `tools/perf_ticks.py`、`perf_room.py`、`perf_browser.mjs`、`perf_network.py` | 性能诊断 | 区分物理步、读回、检测、WebGL 和网络开销。浏览器帧率、房间 RTT 都不能代替实车曝光到接收的延迟。 |
| `tools/package_release.py`、`deploy/`、`runtime/`、根目录启停与检查脚本 | 仿真交付 | 桌面包、服务、客户端、依赖与访问管理。实车的固件签名、启动和恢复由各硬件工程管理。 |
| `web/index.html`、`app.js`、`vehicles.js`、`lab.js`、`style.css`、`lab.css`、`operator.css`、`cockpit.css`、`cross.css` | 仿真 UI | 连接房间、选席、输入、车辆版本、传感器实验和遥测。浏览器失焦、重连和 Worker 状态属于桌面运行条件。 |
| `web/arena.js`、`cabin.js`、`vendor/three.core.js`、`vendor/three.module.js`、`vendor/GLTFLoader.js`、`vendor/BufferGeometryUtils.js` | 仿真 | Three.js 使用全场状态、插值、材质、阴影与网格构造画面。实车不具备这些已知状态，渲染画面不可替代传感器输入。 |
| `web/navigation.js`、`cross.js`、`team-ui.js`、`match.js`、`comparison.js` | 仿真 UI | 导航状态、关节和轮速、仿裁判叠加、比赛与评分对照。可复用显示语义，控制权和安全联锁不由 UI 承担。 |
| 本分支 `tools/rmsim_cli.py`、`arena/flash.py`、`arena/drive_abi.py`、`.vscode/` | 仿真交付 | 远程上传和回滚针对房间席位。程序部署状态与浏览器实际激活状态分别检查。回滚不恢复时间，也不改写实车。 |
| 本分支 `tools/import_cad_robot.py`、`tools/cad_sources.py`、`arena/cad_package.py`、`arena/custom_robot.py`、`profiles/cad-manifest.schema.json`、`profiles/cad-import-example.json` | Real→Sim、重标 | 标注、归一化、结构验证、运行时装配。自定义包里控制器另按 ABI 验收。几何检查通过后仍要复测整车质量、四角载荷、轮位、外参和接地。 |

## 3. 逐项核对视觉模型与数据来源

### 装甲识别和跟踪

```text
本席 MuJoCo 相机 + 本机位姿 + 队色
  → 按相机参数生成 RGB
  → 色差和亮度阈值 → 灯条连通域 → 配对与裁剪 → MLP 二分类
  → 去畸变反投影 → 候选排序 → 单条轨迹的卡尔曼更新
  → 操作手 HUD / 哨兵策略 / 通用装甲辅助
```

| 文件与入口 | 实际行为 | 迁移判断 |
|---|---|---|
| [相机配置](../profiles/camera-hikvision.json)、[加载器](../arena/camera_config.py) | 默认 MV-CA016-10UC，1440×1080，按标称 6 mm 焦距推算 fx、fy 约 1739.13 px，主点居中，畸变全零，四车型安装修正为单位变换。30 fps、33 ms、零噪声是仿真假设，`metadata.calibrated=false`。 | **重标**。加载器检查格式、有限值与取值范围，不检验标定精度。显式路径优先于 `RM_CAMERA_CONFIG`，再到默认文件。每次新建视觉实例时加载。 |
| [视觉标记](../arena/fiducials.py)、`arena/cart.py`、`cross.py`、`sentry.py`、`world.py` | 每车定义本席相机与可见标记，侧灯条按队色和生存状态切换。标记不参与接触，渲染和训练共用同形状的灯条与白色字块。 | **仿真**。共用外观使合成训练和测试偏向同一分布。真实灯板、字符、灯罩、熄灯余辉与反光需另采。 |
| [检测设置](../profiles/armor-detector.json)、[感知实现](../arena/armor_vision.py) 的 `Pinhole` | 800×600 RGB。按原尺寸缩放焦距与主点，支持 Brown–Conrady 五参数正向与逆向投影。`render` 还负责对理想离屏画面采样。 | **移植、重标**。保留点投影和逆畸变，真实相机替换 `mj.Renderer`。检查 ROI 与缩放后的像素中心，避免给实拍帧二次添加畸变。 |
| `find_lightbars`、`pair_lightbars`、`_extract_patch` | RGB 色差阈值 54、亮度阈值 91，四连通域和几何筛选。候选框采样为 16×16，将灰度和非负队色色差分别展平拼接。 | **移植、重标**。前级漏检无法靠分类器恢复。单色输入没有现有红蓝色差信号，需另设识别方案。 |
| `ArmorClassifier`、[随库权重](../local-models/armor-detector-weights.npz) | NumPy FP32 两层 MLP，512→32→1，ReLU、截断 logit 和 sigmoid，默认阈值 0.50。加载检查 `w1,b1,w2,b2` 的维度与有限性，禁用 pickle。 | **可直接读取权重，迁移需验证**。这里只做候选真伪二分类，不输出机器人身份、字符类别或整图目标。仓库未提供已验收的实车推理引擎。 |
| [训练器](../tools/train_armor_detector.py) | 正样本距离 0.8–6 m，含姿态、曝光、增益、光照和噪声随机化。加入错配、单条、墙面及 UL3、UC 背景。768 帧和 192 帧主场景分别用种子 42、43，训练时用投影真值标注。 | **仿真训练**。脚本保存前要求 precision ≥ 0.95、recall ≥ 0.92、F1 ≥ 0.95，漏提案计入 FN。该门槛只约束合成验证。用 `RM_ARMOR_CONFIG` 和 `RM_ARMOR_MODEL` 指向独立实验副本，避免覆盖基线。 |
| `ArmorVisionSystem._backproject`、`_detect_in_frame` | 假定小装甲灯条间距 0.135 m、高 0.055 m，以去畸变后的角尺寸估深，按斜视判据选择尺度，接受深度 0.45–7.5 m。按深度、居中程度、置信度排序，最多返回四个候选。 | **移植、重标**。训练距离覆盖小于配置接受范围。复测不同板型和姿态下的深度偏差。区分沿光轴的深度与三维欧氏距离。 |
| `ArmorKalmanTracker`、`VisionTrack` | 只用排序首项更新一条常速度轨迹，状态为三轴位置和速度。队列按模拟延迟交付，用采集时刻更新并外推至当前时刻。默认 1 帧确认、1.2 m 跳变重置、最长 0.45 s 无测量外推。 | **移植、重标**。多目标交叉时可能切换身份。需实测过程和量测噪声、关联与重建条件。区分本帧检测、外推中、超时失效，`valid` 不能单独代表新鲜观测。 |
| [策略消费者](../arena/sentry_engage.py)、`arena/nav_session.py`、`arena/session.py` | `VisionEngagementPolicy` 与 `universal_armor_assist` 消费跟踪结果和本车运动。房间可复用哨兵自主相机，按订阅管理生命周期。 | **移植接口、重标**。本车真值姿态、关节反馈、点速度和仿真裁判均换成有时间戳、有效位及不确定度的实机数据。保留人工接管与失效保护。 |
| `web/operator.js`、`web/app.js`、`web/arena.js` | HUD 使用服务端检测和轨迹。浏览器按独立视图重投影，显示当前与 0.2 s 后预测位置。 | **仿真显示**。屏幕框位置还受镜头、插值和画幅影响。诊断识别误差时先看原始传感器像素。 |

本分支的 `arena/custom_robot.py` 在生成 MJCF 时把 `CAMERA_MAIN` 的 FLU 位姿变换到 MuJoCo 相机轴系。没有此节点时采用默认挂点。`arena/camera_config.py` 对没有单独配置的 `custom:<id>` 采用零安装修正。CAD 名义挂点与实测修正应分开保存，避免重复应用同一外参。

随库 NPZ 的 SHA-256 为 `31e23bf80b2caae887e03a414a31328f6d984d2bc9d9f50b0561c8a8932981ff`。记录实验时同时保存设置文件和相机文件散列。权重独立更换后，预处理或标定不匹配仍可产生数值正常的错误结果。

[RGB 隔离测试](../tests/test_armor_vision_zero_cheat.py)只允许检测模块使用本机相机、RGB 渲染及规定依赖，禁止读对方位姿、几何、射线、深度或分割。**零对手真值仍使用理想的本机相机位姿**。`ArmorVisionSystem.update` 取本机 `cam_xpos` 和 `cam_xmat` 将测量变换到世界系。实机需要同一曝光时刻的本机位姿估计。光有内参和一帧 RGB 不能恢复这条链路。

### UC 能量机关与浏览器标定板

| 路径 | 数据源与结论 | 实车补项 |
|---|---|---|
| [机关环境](../arena/rune.py)、[机关跟踪](../arena/cross_vision.py)、`arena/cross.py`、`arena/sentry.py` | `RuneVisionTracker.update` 读取头部仿真位姿与 `rune.side_for_position`，内部调用 `active_target` 和未来时刻的 `panel_center`。画面坐标来自几何投影，置信度随视场条件赋值。此路径没有相机像素分类器，也没有使用装甲 MLP 或装甲卡尔曼滤波。 | **仿真真值路径禁止上车**。可保留 `VisionTarget` 的消息语义。另建只接受实拍图像、标定和本机观测的前端，检测中心、面别、面板与灯态，评估时间连续性、遮挡和不确定帧拒识。 |
| `arena/cross_vision.py` 中的相机常量 | 名义 640×480、水平与垂直视场 64° 和 48°，更新间隔 16 ms，处理时延假设 12 ms。它与海康预设相互独立。声明 `AIM_TTL_MS` 不能证明接收端已执行超时保护。 | 统一使用实测内外参和设备时间戳，按真实链路时延验收接收端超时。将仿真真值限制在离线评分端。 |
| `web/rune.js`、`web/rune-view.js`、`web/rune.css` | GLB 转子分离、灯效、观察窗与驾驶开关。观察窗使用本地旁观镜头和房间状态。 | **仿真展示**。观察窗截图与面板编号不得成为实机检测输入。 |
| [镜头目录](../profiles/camera/catalog.json)、[浏览器相机](../web/camera.js)、`web/vendor/aruco/aruco.js`、`web/lab.js`、`arena/feeds.py` | `cs060-lab` 是另一台 MV-CS060-10UC-PRO 的实测内参，另两款 CA013 是示例。预览经 Three.js 离屏畸变、亮度和噪声处理，像素解码 `ARUCO_MIP_36h12` 的 ID 42。可选外部镜头仅接收参数子集。 | **仿真预览、标定思路可移植**。能读出标记只证明该预览链路可用。不得把 CS060 的参数套给 CA016，也不能用预览滑条推算真实快门和增益。 |

## 4. 实车视觉交付清单

下列项目是待补工作和建议交付证据。先做离线回放与只记录的实车观测，闭环测试另走车队台架流程。外部驱动与运行时列作候选，具体版本及兼容性需要目标机验证。

### 4.1 采集与光照

- [ ] 为每台相机登记序列号、接口、固件、镜头、焦环位置、图像方向、ROI、分辨率、帧率、像素格式。按设备支持情况选择 Hikvision MVS SDK 或 V4L2，跨进程可用 ROS 2 `image_transport`。实现设备绑定、缓冲池、取流、掉线重连和帧计数。
- [ ] 固定 Bayer 排列、去马赛克、RGB/BGR 顺序、位深、步长和灰度转换。用色卡与红蓝灯板检查通道，留一组原始帧和转换后的逐像素参考值。
- [ ] 现场分别采装甲 LED 和能量机关的明暗档，锁定手动曝光、模拟增益、白平衡及必要的伽马设置。记录饱和像素比例、灯条宽度、背景对比和频闪条纹。换场、换灯、换镜头后复验。
- [ ] 用实拍序列估计最快边缘位移速度 `v_px_s`，按允许拖影 `b_px` 设快门预算 `t_exp_s ≤ b_px / v_px_s`。这是局部匀速估算。用快速转动、横移和低照实拍同时验证拖影与欠曝，不能用帧间隔直接代替曝光时间。

### 4.2 内参、外参与坐标

- [ ] 在实际采集模式下覆盖中心、四角、多距离和倾角，求 `K = [[fx,0,cx],[0,fy,cy],[0,0,1]]` 和 `D = [k1,k2,p1,p2,k3]`。保存原始标定图、角点、重投影残差分布和独立验证集。裁剪先减 ROI 原点，再按输出尺寸缩放并核对像素中心。
- [ ] 明确刚体变换记号，`T_A_to_B` 将 A 系齐次坐标变换到 B 系。测量并验证 `T_cam_to_gimbal`、`T_imu_to_cam`，记录安装在哪个刚体、米与弧度、轴方向、四元数顺序。跨运动关节的变换必须带时间和关节角，不能保存为单一刚体常量。
- [ ] 光学系采用右、下、前，MuJoCo 相机采用右、上、后，车体系采用前、左、上。先用中心及四角已知点验证轴向，再在不同云台姿态和车体倾角下验证同一静止标记的世界坐标一致性。把机械回差、形变和拆装复现误差计入报告。
- [ ] 分开保存原始畸变图与校正图的参数。若输入已矫正，使用新内参及相应畸变约定。分别报告像素误差、方向误差、距离分段偏差，防止单一平均值掩盖边缘问题。

### 4.3 时间同步与过期处理

- [ ] 记录硬件曝光触发、曝光起止或中点、相机帧号、主机单调时间、IMU 和云台编码器采样时间。测量各时钟偏移与漂移，检测时间回绕、设备重启和序号跳变。
- [ ] 保存带时标的 IMU、关节角和底盘位姿环形缓冲。查找包围曝光中点的两个样本，对连续展开的关节角插值，对姿态采用四元数插值。缺少包围样本、跨度过大或同步失锁时标记无效。
- [ ] 分别记录曝光、读出、传输、排队、预处理、推理、跟踪、发送和下位机接收。用 **10–40 ms** 作为待检验的延迟区间，统计实际 p50、p95、p99 和最差值。按采集时刻更新跟踪器并报告当前观测年龄，禁止把到达时刻当成采集时刻。插值可校正位姿错配，物理延迟仍存在。
- [ ] 压测乱序、重复、长队列、丢帧、时钟倒退和旧帧重放。设置有界队列与最大年龄，记录每次丢弃原因，重连后清理旧轨迹。热机满载时重新测量。

### 4.4 数据集与机载推理

- [ ] 按场馆、日期、相机和完整视频段划分训练、验证、盲测集，隔离相邻帧。标注红蓝、板型、亮灭、遮挡、截断、远近及负样本。机关另标中心、面板、灯态、不可判定和时间连续段。
- [ ] 补齐真实场馆眩光、亚克力反射、LED 光晕与过曝、逆光、频闪、拖影、遮挡、同色广告、交叉运动和无人空场。保留失败前后连续序列。用真实统计调整合成扰动，并在未参与调参的实拍集复测。
- [ ] 分层报告灯条提案召回、候选分类 precision/recall、整帧误报、距离和姿态误差、轨迹切换、丢失时长与重建时间。机关独立报告中心误差、灯态混淆和无效帧拒识。单报合成 F1 或演示视频无法验收。
- [ ] 先建立 NumPy FP32 参考。若选择导出 ONNX，保存预处理、张量布局、输入范围、权重散列和输出约定。用同一组 RGB、ROI 和特征逐层对照，包含分类阈值附近及无候选帧。
- [ ] 在目标 NUC 上评估 ONNX Runtime 或 OpenVINO，在实际 Jetson / Orin 模组上评估 TensorRT 或适配的 ONNX Runtime。需要量化时用代表性实拍数据校准 INT8，并与 FP32、FP16 比较分场景误差。连同 CPU 提案、拷贝和队列测全链路时延、内存、温升与降频。小型 MLP 的计算量不能代表整个处理预算。

### 4.5 下位机与失效保护

- [ ] 明确定义上位机与下位机消息契约，覆盖协议版本、类型、长度、序号、采样时间、时钟域、有效期、坐标系、单位、有效位和状态。串口或 USB-CDC 约定帧同步、字节序、CRC 覆盖区间与重同步。CAN 或 EtherCAT 另核对标识符、映射、周期和完整性检查。使用同一组有效帧与损坏帧做双端测试。
- [ ] 接收端独立检查心跳、看门狗、消息年龄和序号，区分链路在线与视觉有效。对断流、视觉丢失、时间异常、CRC 错误、非有限值或进程卡死，撤销视觉授权，自动控制请求归零并进入板级定义的安全状态。保留硬件急停和人工优先，禁止复用失效前的最后一条指令。
- [ ] 在无执行输出的测试台注入故障，记录从故障到失效保护的时间、状态迁移和恢复条件。分别验收上位机失效、下位机独立超时以及重新使能。房间中的 Worker 退出、`max_coast_s` 和 HTTP 回滚均不能代替这些测试。

## 5. 把现场失败带回 field_RL

**现有能力**　`Room.finish_record` 保存带场地、阵容、车辆设置和时间戳的世界状态帧，本分支另存按席刷写元数据，`Room.replay` 用于观看。该录像缺少原始曝光、同步 IMU 和总线采样，不能用来重新执行实拍视觉。基线未提供 rosbag2 读入、硬件采集或真实 RGB 注入适配器。以下为建议的外部采集和回放接口。

| 阶段 | 产物与操作 | 完成依据 |
|---|---|---|
| 现场记录 | 用 rosbag2 或按时间索引的原始帧与 JSONL 保存 RGB、CameraInfo、触发、IMU、轮速、舵角、云台编码器、点云、裁判输入、命令与反馈。保留故障前后窗口。 | 每条记录有来源、序号、采样与接收时间、单位和有效位。单独保存时钟映射和丢包计数。 |
| 固定试验条件 | 记录 Git 提交、固件、CAD、控制器包、相机参数、权重、推理引擎、驱动、车辆载荷与场馆条件。脱敏并剔除房间密钥。 | 可从版本号与 SHA-256 找到同一组文件，保留原始记录和只读副本。 |
| 观测回放 | 新建独立回放适配器，按采集与交付时间推进虚拟时钟。以原始 RGB 和插值本机位姿替代渲染端，复用灯条、分类、反投影和滤波计算。导航只构造 `SensorPacket`。 | 同一数据与版本重复运行，逐帧比较候选、置信度、轨迹时间、失效原因和导航输出。标注与参考真值只交给离线评分器。 |
| 动力学复现 | 从相同初始条件在隔离 `World` 重放带时标的驾驶输入，对齐速度阶跃、制动、转向、四角静沉和回弹。用测量值约束质量、阻尼、刚度、摩擦与延迟。 | 区分实测输入回放与闭环仿真。更换控制策略后，旧传感器记录不能代表新路径上的观测。用独立工况核对拟合前后的残差。 |
| 回归与发布 | 把最短失败序列做成可重放、脱敏的回归夹具。比较旧版本与候选版本，保留失败样例和回退包。 | 先过隔离与仿真回归，再过只读实拍、台架与板级放行。每一步记录验收阈值、实际数值和责任人。 |

### 仓内验证索引

| 要验证的边界 | 已有证据 | 仍需实测 |
|---|---|---|
| 导航只读许可观测 | `tests/test_odin1_zero_cheat.py`、`test_odin1_nav.py`、`test_odin1_trajectory.py`、`test_scan_parity.py`、`test_sentry_nav.py` | 雷达、陀螺和轮速误差分布，动态外参，丢包后的行为。 |
| RGB 无对手真值，测距和时延可重复 | `tests/test_armor_vision_zero_cheat.py`、`test_armor_vision.py`、`test_operator_vision.py`、`test_operator_vision.mjs` | 实拍盲测、位姿漂移、多目标切换和断流。 |
| 镜头、标定板与显示 | `tests/test_camera.py`、`test_camera_config.py`、`test_camera_browser.py`、`test_lab.py`、`test_operator_browser.py` | 畸变残差、手眼误差、曝光同步。浏览器截图只作显示证据。 |
| 机关与装甲消费者分离 | `tests/test_rune.py`、`test_rune_browser.py`、`test_cross_rune_vision.py`、`test_universal_aim_and_rune.py`、`test_sentry_autonomous_combat.py` | 真实机关图像前端和独立的无真值审计。现有机关功能测试不覆盖这一项。 |
| 底盘与控制律一致性 | `tests/test_vehicle_pack.py`、`test_cboard_offline.py`、`test_ecat_offline.py`、`test_cross_native.py`、`test_cross_gimbal.py`、`test_cross_shooter.py` | 电机反馈、现场总线、机构净空、失效保护和实物验收。 |

进一步核对可查阅[相机链路](camera.md)、[Odin1 审计](ODIN1_ZERO_CHEAT_REPORT.md)、[底盘控制](cross-motion.md)、[云台参数来源](cross-gimbal.md)、[发射机构模型](cross-shooter.md)和[质量来源](mass-sources.md)。
