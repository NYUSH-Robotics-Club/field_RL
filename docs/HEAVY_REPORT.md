# Heavy in UL3 mixed rooms

**实体路径尚未通过。** 原始 STEP 网格显示腕部自碰撞。当前轨迹只供仿真和排查，不能下发实车。 下图为旧版操作示意。

红方 03、蓝方 03 对应席位 2、5。出生位按 **H**，机械臂夹住橙色 p72，搬运黑色发射模块，沿白色接收槽水平插入。白色弹链、设备舱和桁架始终留在车上。等机械臂归位再瞄准。正赛按 **J** 换弹，按 **F** 或在操作手视角点左键。自由训练直接开火。回原位按 **H** 反向拆回工作台。

| [工作台待取](screenshots/heavy/heavy-stowed.png) | [双爪夹住 p72](screenshots/heavy/heavy-assembling.png) |
|---|---|
| ![白色舱体留车](screenshots/heavy/heavy-stowed.png) | ![夹爪与握把](screenshots/heavy/heavy-assembling.png) |
| [装入槽内](screenshots/heavy/heavy-mounted.png) | [42 mm 弹丸飞行](screenshots/heavy/heavy-firing.png) |
| ![锁紧](screenshots/heavy/heavy-mounted.png) | ![发射](screenshots/heavy/heavy-firing.png) |

## Assembly Zone

[现有场地](../arena/terrain.py)的红方倒角工作台范围为 X −6 至 −5.25、Y 3.55 至 4、顶面 Z 0.403 m，蓝方绕原点转 π。下表为[仿真选定的车位与模块基准](../arena/heavy.py)，单位 m、rad。角度绕 Z，零位沿 +X。

| 队伍 | 工作台 | p286 世界坐标 | 底盘 XY | 底盘偏航 | 模块偏航 |
|---|---|---|---|---|---|
| 红 | red_corner | (−5.412, 3.740, 0.403) | (−4.922, 3.610) | −π/2 | −π/2 − 0.55 |
| 蓝 | blue_corner | (5.412, −3.740, 0.403) | (4.922, −3.610) | +π/2 | +π/2 − 0.55 |

混编哨兵出生 X 调至 ∓4.357 m，仍在自由训练原有补给圈内。未抓取时模块位姿由世界支承锁定。UL1、UC 使用地面或实际坡面。停车时将世界基准变换到车体 FLU，距标称 (−0.130, −0.490, 地面高度 + 台地高差) 小于 36 mm、姿态误差约 1.62° 以内且全路径逆解通过才可启动。工作台越界拒绝 H，不跨场吸附。这个启动窗口不代表所有极限车位的实体间隙都已验证。

## CAD findings

源文件 `底盘放大版-3.STEP` 的 SHA-256 为 `15bcecadf4f1da72b109514947a921fb3796ec3a5051980f4261f3d525336487`。 AP214 中 1,078 条颜色记录相同，显示分色由转换器指定。按 PRODUCT 顺序编号，335 个产品、284 个叶定义、681 个出现项、607 个叶实例、2,746,754 个源三角形。转换后保留 606 个叶实例，24 组、158,487 个显示三角形。简化显示网格前先做实体积分。`added_kg = 0.0`。

[转换器](../tools/build_heavy.py)与[质量账本](../local-models/heavy-budget.json)对成品采用单件预算，对其他零件使用钢 7850、铝 2700、碳板 1550、聚合物 1120、复合件 1350 kg/m³。质量均待称重确认。

p228 连接处底垫随 DetachHead 移动。若将其固定，p286 抽出 10 mm 即重叠 17,818.693 mm³。按 1350 kg/m³ 复合材料估算，改用 1120、1350、2700 kg/m³ 时分别为 178.18、214.77、429.54 g。重合的 p265 J1-J2侧板-2 去重一次（−74.909 g）。夹爪两套舵机各 54 g，按实体体积在壳体与舵盘间分摊，消除重复计重（−108 g）。p166、p69 沿 Y 修正 +0.150633 mm。

### Physical estimates

中立装头、折臂、悬架零行程。整车坐标采用车体 FLU，可拆件采用 p286 底面基准。惯量绕各自质心，顺序为 xx、yy、zz、xy、xz、yz。

| 构型 | kg | 重心 mm | 惯量 kg·m² |
|---|---:|---|---|
| 整车 | 22.82588624541 | −34.805897, −35.517977, 89.860932 | 1.080509828, 0.937902469, 1.189110381, 0.024151680, 0.059255335, 0.051330091 |
| DetachHead | 1.86243141834 | 36.295039, −4.540645, 52.729755 | 0.003624922, 0.008906137, 0.009266059, 0.000889728, −0.000775483, 0.000113605 |

可拆件包括 p72 握把、p228、p286、p69、p166 和发射器（p95、p76、两片 p173、p42、p18、p195、p221、p22）。p286 估算 933.651 g。Frame 8.384461 kg，YawCradle 1.220450 kg，PitchCradle 2.461988 kg。白色弹舱、桁架、导轨及锁件始终留车。

## p72 抓取与实体复核

八轴机械臂通过 J6 四连杆闭环驱动腕部。夹爪以 `GRASP_PITCH = −10°` 抓住 p72，向车内抬升，保持模块水平。10.4 s 抓稳，13.7 s 提起，18.6 s 到槽口，19.8 s 锁紧，27.6 s 收臂。 [八轴模型](../arena/heavy_arm.py)中四连杆的机架、曲柄、连杆和摇杆分别长 70、33、69.260378、39 mm。J6 的两被动角由圆交点决定，MuJoCo 使用销轴闭合约束。轴限位为规划假设。相对模块抓点 (14, 0, 127) mm，p72 沿 X，截面 10 × 10 mm。手姿态为 `Rz(−0.55) Ry(−π/18)`，模块为 `Rz(−0.55)`。抓持焊接使用逆俯仰和对应平移。拆卸逆序执行。

[OpenCascade](../tools/heavy_dock_cad.py)在 11 个夹角位置检查张开至 0.4198018 rad 的过程。两侧 p327 张开净距 26.149641 mm，闭合残隙小于 0.000006 mm。p304 到握把最小 1.07365 mm。胶垫到 p286、p151 锁止板、p228 最小分别为 19.432、14.432、45.025 mm。原始 p166、p69 与 p9 的重叠为 11.375、25.984 mm³，修正后沿 148 mm 行程按 10 mm 及终点采样，导轨干涉为 0 mm³。夹爪总成与 p72、p228、其余 DetachHead、导轨、锁止板及其余 PitchCradle 的最大交叠分别为 0 mm³。p103/p212 永久支承孔圈原始相位偏差 16.655°，最近孔心距 11.587 mm。实物仍需核实公差和孔位。

### 路径限制

[原始网格审计](../tools/heavy_path_audit.py)按 50 ms 及所有关键帧采样。红蓝各测 XY 同向偏移 0、−5、+5 mm，保留全部 259 对。工作台静置与导轨滑配分开处理。未检出车架、轮组、工作台或接收器意外碰撞。**腕部最小间距为 0 mm**。ForearmRoll 与 Gripper、JawA、JawB，WristCrank 与 Gripper、JawA，WristCoupler 与 Gripper，以及 Forearm 与 JawA 均发生相交。500 Hz 正反向最大关节速度 2.418934 rad/s、加速度 15.146672 rad/s²，TCP 峰值 0.290469 m/s，均在 3、90、0.40 的限值内。相机独立检查见[腕部报告](heavy-vr-arm-report.md)。

在实际轨迹的两个端点，用 OpenCascade 对变换后的原始实体直接求交。角度以 rad 表示，J6 为主动曲柄角，J7 为相对摇杆角。

| 事件 | J6 | J7 | 零件对 | 交叠 mm³ |
|---|---:|---:|---|---:|
| 取件，第 5200 步 | 2.34612991 | 0.56440086 | p11 Back Plate × p319 J6D | 1151.902 |
| 锁紧，第 9900 步 | 0.47480006 | 2.16639657 | p11 Back Plate × p61 J6B | 822.830 |

对每组 J6/J7，从实际正运动学取 J4 到 J7 的位移，以夹爪坐标表示，再从目标 TCP 减去夹爪偏置和该位移。肩到 J4 的长度上界为 336.921 mm。在 246 × 621 个角度样本内，仅要求 ForearmRoll 和 Gripper 无相交便得到下列距离下界。每一行的可达且无碰样本均为零。此结论限于当前四连杆分支、规划范围和 0.01 rad 网格。

| 夹爪俯仰 | 取件最短距离 mm | 锁紧最短距离 mm |
|---|---:|---:|
| 0° | 555.096 | 500.150 |
| −10° | 530.566 | 482.453 |
| −20° | 502.615 | 461.147 |
| −25° | 487.456 | 449.191 |
| −28° | 478.007 | 441.616 |

还能用高度独立检查方向约定。152,766 组角度中有 30,750 组通过 ForearmRoll 与 Gripper 这一对的相交检查，J7 均在 [−2.28, −1.04] rad。以摇杆角 r 和 J7 角 h 表示，从 J4 指向 J7 的单位向量在车体 Z 上的分量为 `cos(r) sin(h − GRASP_PITCH)`。取 −20° 或 −25° 时该值均为负，意味着 J4 还要高于 J7。取件时 J7 已高于肩点加 336.921 mm 的上界。核对其他扫查结果时，应同时核对两块支板是否计入 ForearmRoll，以及旋转矩阵由哪个坐标系映射到哪个坐标系。

−20° 时试算路径另有腕部与接收器相交，−25° 时夹爪壳体碰接收器。选择 −10° 保留外部间隙。更大倾角也有代价，−70° 虽进入取件距离上界，壳体已与握把和接收器相交。

## 42 mm module and interlocks

水平中位 p95 轴线沿 +X，p221 末端为 (268.72451, −1.230633, 275.639814) mm。弹道跟随偏航和俯仰。折臂侧由偏航相关的俯仰限位保护。源装配只有一套 p195、p18、p42，未镜像增件。仿真仍使用双驱动等效发射模型，未证实实车双轮压缩量、供弹和测速性能。

锁紧同步 RMUL 裁判，拆下恢复 module 禁射。UL3 正赛升级后 450 HP、热容 250、冷却 66/s、限速 16.5 m/s。初始 200 金币，J 每发 10 金币。自由训练 200 发。仿真单发约 15.37 m/s，增加 100 热量，对有效装甲命中 200 HP。手动夹爪需退回并退出点动才放行。

## 装头连接结合部受力分析与实车结构建议

[测量程序](../arena/heavy_dock.py)在约束求解后通过 `mj_mulJacTVec` 单独投影当前焊接的六行乘子。以模块侧 p286 基准报告轴向力、平面剪切合力、弯矩合量和扭矩。搬运时力矩平移至 p72。表中为每列绝对峰值，各分量未必同时出现。

| 500 Hz 工况 | 轴向 N | 剪切 N | 弯矩 N·m | 扭矩 N·m |
|---|---:|---:|---:|---:|
| A 静载 | 18.268 | 0.028 | 0.668 | 0.001 |
| B 入槽及锁紧 | 18.332 | 3.886 | 0.739 | 0.462 |
| C 加速、制动、自旋、撞墙 | 135.623 | 239.715 | 20.472 | 16.745 |
| D 云台正反快速换向 | 19.483 | 10.482 | 0.908 | 0.347 |
| E 单发及连发 | 19.613 | 29.805 | 1.012 | 0.013 |

静载轴向力与 1.862431 kg 的重量一致。入槽首帧 18.263 N。搬运抓持峰值 18.857 N、0.501 N·m。撞墙前速度大于 1.55 m/s，峰值间隙 0.049755 mm、横向偏差 0.129133 mm。数据来自 2 ms 步长、规定关节运动和刚性抓持。内部碰撞未纳入该动力学求解，结果不能用于证明摩擦抓持、防脱或结构强度。

## Wheels, suspension and armor

四轮各含 p98、p125、p170、p197，单轮 3,584 个三角形、0.50407020537 kg，绕轴惯量 0.00143124466 kg·m²。重心沿轴向外偏 3.27846 mm，左右镜像。轮半径 76.99 mm，假设滚子交替 ±45°。轮心调平至 −52.673 mm，地面 −129.663 mm，车架离地 53.503 mm。悬架行程 −18 至 +22 mm，单轮刚度 5569 N/m、阻尼 174 N·s/m。模块置于台上时，按 FR、FL、RL、RR 计算的预压为 6.783、4.588、7.673、10.118 mm。四片 p62 AM02 供裁判、标记与碰撞共用。

Each torque-limited spherical contact drives one diagonal direction and rolls freely on the transverse axis. For roller sign s, hub (x,y) and radius R, the actuator rate target is `(vx − s·vy + (−y − s·x)·ω)/(√2·R)`. Wheel speed error produces up to 3 N·m per actuator. Separate contact boxes represent rails, belly, side cases, electronics, carriers and payload sections. Splitting the frame and head preserves open space for collision and lidar queries. The original single-box approximation caused a mixed-room corridor regression.

## Offline EtherCAT controller migration

The [existing migration notes](ethercat.md) identify the crosstunnel-infantry input mapping at revision `828d42885556acfbd530a345ff9c9a01de331af1`. Heavy reuses the simulator's normalized WASD, Q/E and Shift conventions and [cycle.h](../profiles/control/ethercat/cycle.h). All timing is virtual. No SOEM, network or device interface is involved.

| Source | Heavy implementation |
|---|---|
| Upstream keyboard input → `ethercat.cpp` | [heavy_ethercat.cpp](../profiles/control/heavy_ethercat.cpp) keeps the same `drive.h` v1 entry points and feedback units. |
| `RMClock`, `RMSample`, `RMCycle` | [HeavyEthercatController](../arena/heavy.py) keeps a separate sequence, tick count, microsecond remainder, previous command and status per seat. |
| `rm_offline_advance` | A 40 ms browser call advances 20 cycles with the same observation. A partial tick holds, brake clears immediately, and invalid inputs, sequence errors, samples older than 120 ms or invalid elapsed time clear motion. |
| `mobility` | Normal/boost limits are 0.8/1.6 m/s and 1.1/2.2 rad/s. Planar vector slew is 2.4 m/s² and turn slew is 4.8 rad/s². Feedback subtracts 20% of overspeed without reversing the request. |
| Physical output | The four wheel loops use the measured asymmetric lever arms. Brake increases speed-error gain from 0.32 to 0.36. `velocity_cmd=True` accepts a pre-ramped SI command with physical clamping. `set_vehicle` rescales mass and inertia proportionally and updates springs, damping, preloads and torque limits for that seat. |

The package contains the [vehicle settings](../profiles/heavy-ethercat.json) and a zero-import Wasm module with `abi`, `step`, `forward`, `left`, `ccw`, `ecsim_status` and `ecsim_ticks`. The browser Worker sends SI targets directly to Heavy, CrossTunnel and Sentry. Heavy limits target speed and acceleration at each physics step. The legacy pre-ramped input remains available. See the [live flash guide](../deploy/vscode/README.md#直接刷写-8765-比赛房) for the seat 2 command.

## Rebuild and verify

Run from the isolated worktree with the original file outside Git. The converter checks its digest and topology before using the product mappings. The runtime environment stays separate from OCP and Zig.

```sh
TMP_BUILD="$(mktemp -d)"
uv venv --python 3.12 "$TMP_BUILD/cad"
CAD_PY="$TMP_BUILD/cad/bin/python"
uv pip install --python "$CAD_PY" cadquery-ocp-novtk==7.9.3.1.1 \
  numpy==2.5.5 fast-simplification==0.1.13 meshoptimizer==0.2.30a0 ziglang==0.17.1
STEP="$PWD/底盘放大版-3.STEP"
"$CAD_PY" -B -m tools.build_heavy "$STEP" --dest "$TMP_BUILD/a"
"$CAD_PY" -B -m tools.build_heavy "$STEP" --dest "$TMP_BUILD/b"
for part in heavy.glb heavy-model.json heavy-budget.json heavy-head-geometry.json; do
  cmp "$TMP_BUILD/a/$part" "$TMP_BUILD/b/$part" || exit 1
  cmp "local-models/$part" "$TMP_BUILD/a/$part" || exit 1
done
"$CAD_PY" -m tools.heavy_dock_cad "$PWD/底盘放大版-3.STEP"
uv pip install --python "$CAD_PY" python-fcl==0.7.0.11
"$CAD_PY" -m tools.heavy_path_audit "$PWD/底盘放大版-3.STEP"
export RM_ZIG_PYTHON="$CAD_PY" PYTHONPATH="$PWD"
PY=.venv-Darwin/bin/python
"$PY" -B -m tools.heavy_wrist_audit
"$PY" -m tools.build_drive profiles/control/heavy_ethercat.cpp \
  --vehicle profiles/heavy-ethercat.json --output "$TMP_BUILD/heavy-ethercat.rmcar.json"
cmp profiles/heavy-ethercat.rmcar.json "$TMP_BUILD/heavy-ethercat.rmcar.json"
"$PY" tools/rmsim_cli.py check profiles/heavy-ethercat.rmcar.json
```

For the full suite, supply the pinned UC scene cache, the adjacent reference repositories under `RM_REFERENCE_ROOT`, Chrome and Node with Playwright available. Set `NODE` to the Node executable. The live UI runner creates disposable loopback listeners on port 0 and runs `"$NODE" --test tests/*.mjs` with their URLs. The Heavy fixture uses its own temporary UL3 mixed room.

```sh
export PYTHONPATH="$PWD" OPERATOR_PYTHON="$PWD/.venv-Darwin/bin/python"
"$PY" -m unittest discover -s tests -p "test_*.py" -v
HEAVY_LOAD_REPORT=1 "$PY" -m unittest -v tests.test_heavy_dock_loads
"$PY" tools/check_live_ui.py
# Optional recapture
HEAVY_SCREENSHOTS=1 "$NODE" --test tests/test_heavy_ui.mjs
```

### Verification results

在本地 macOS、Python 3.12、500 Hz 下复核。两次导出和安装目录逐字节相同。EtherCAT 离线检查覆盖 128 种输入，失败 0。下表记录安装文件 SHA-256。

| 文件 | SHA-256 |
|---|---|
| heavy.glb | `b01d7a9843f587fe3f75f67efe046eb93322bd21a03438a6f30adc8492495c08` |
| heavy-model.json | `2b7d2f061b801aac7d903c5bfb28e7f84f92810514bbfe632ed06aa000d94249` |
| heavy-budget.json | `78e2a52eab22f7a760641d1742755751e9a6040dc0832ed32d92a8e92b63acff` |
| heavy-head-geometry.json | `bd55ff7c2d24bdee791bfacebb29e8f3a90a20aa86e17985784f98fcf1e9e08d` |

- 三项几何审计中，实体抓取和腕部光心通过。路径审计因七对内部相交失败，未删减检测对。
- `HEAVY_LOAD_REPORT=1` 的结合部测试 8/8 通过。两个 UI 测试文件及两个运行时 JS 文件通过语法检查。Node 专项 3/3 通过，覆盖机构插值、资源释放、WASM 与 Python 一致性，不含 Chrome 联机。
- 指定的八个回归模块共 83 个测试方法，64 通过、19 未通过、0 跳过。按 unittest 子项原始记录有 11 次失败、37 次错误。1 个方法无法绑定监听端口，17 个涉及 CoreGraphics 或相机不可用，另有哨兵 `test_corridor_blocker` 的种子 19 在中心区停留 1.18 s，低于 10 s 门槛。未确定该项是否仅由相机初始化失败引起。
- Heavy 标准发现命令运行 38 项，36 通过、0 断言失败、2 错误、0 跳过。`test_bridge_busy_expired_and_disconnect`、`test_driver_and_lease` 在启动 aiohttp 测试服务器时因沙箱拒绝 bind 而报错。另用临时 `socketpair` 连接 aiohttp 服务端和客户端，保持相同的 HTTP、WebSocket 处理器和断言，Heavy 38/38 通过，热刷写 MatchHTTP 也通过。该补测不覆盖本地端口监听。
- 全量发现命令运行 421 个测试方法，用时 1630.093 s。按方法去重为 **351 通过、56 未通过、14 跳过**。unittest 原始输出为 `FAILED (failures=12, errors=78, skipped=14)`，同一方法可有多个子项或同时产生错误和断言失败。56 个未通过方法中，35 个无法监听端口，12 个直接报 CoreGraphics 连接无效，4 个访问未创建的相机，另外 5 个仅有断言失败（3 个操作手视角、1 个哨兵自主战斗、1 个走廊阻挡）。后五项的独立原因尚未全部确认。
- 跳过的 14 项包括 UC 场景缓存缺失 10 项、缺少相邻 `rm-ecat` 源码 3 项、缺少 `research/rm-cboard-control` 源码 1 项。没有证据将其余失败归因于这些缺失依赖。未执行实车、头显、远端或生产部署验收。
