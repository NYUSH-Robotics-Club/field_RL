# Heavy in UL3 mixed rooms

红方 03、蓝方 03 对应席位 2、5。出生位按 **H**，机械臂夹住橙色 p42，搬运黑色发射模块，沿白色接收槽水平插入。白色弹链、设备舱和桁架始终留在车上。等机械臂归位再瞄准。正赛按 **J** 换弹，按 **F** 或在操作手视角点左键。自由训练直接开火。回原位按 **H** 反向拆回工作台。

**按 Y 或点模式按钮**切换键鼠控车和 VR 控臂。键鼠模式只提供 H 自动装拆，手动机械臂指令由前后端同时拒绝。VR 模式制动并锁定瞄准、供弹、发射与换弹。把模块放稳或锁紧后按 Y，等待自动归位。详见[七轴支点、方向、限位及操作](heavy-vr-arm-report.md)和[Chrome 实拍](screenshots/heavy/heavy-rotation.png)。

| [工作台待取](screenshots/heavy/heavy-stowed.png) | [双爪夹住 p42](screenshots/heavy/heavy-assembling.png) |
|---|---|
| ![白色舱体留车](screenshots/heavy/heavy-stowed.png) | ![夹爪与握把](screenshots/heavy/heavy-assembling.png) |
| [装入槽内](screenshots/heavy/heavy-mounted.png) | [42 mm 弹丸飞行](screenshots/heavy/heavy-firing.png) |
| ![锁紧](screenshots/heavy/heavy-mounted.png) | ![发射](screenshots/heavy/heavy-firing.png) |

## Assembly Zone

[现有场地](../arena/terrain.py)的红方倒角工作台范围为 X −6 至 −5.25、Y 3.55 至 4、顶面 Z 0.403 m，蓝方绕原点转 π。下表为[仿真选定的车位与模块基准](../arena/heavy.py)，单位 m、rad。角度绕 Z，零位沿 +X。

| 队伍 | 工作台 | p25 世界坐标 | 底盘 XY | 底盘偏航 | 模块偏航 |
|---|---|---|---|---|---|
| 红 | red_corner | (−5.412, 3.740, 0.403) | (−4.922, 3.610) | −π/2 | −π/2 − 0.55 |
| 蓝 | blue_corner | (5.412, −3.740, 0.403) | (4.922, −3.610) | +π/2 | +π/2 − 0.55 |

混编哨兵出生 X 调至 ∓4.357 m，仍在自由训练原有补给圈内。未抓取时模块位姿由世界支承锁定。UL1、UC 使用地面或实际坡面。停车时将世界基准变换到车体 FLU，距标称 (−0.130, −0.490, 地面高度 + 台地高差) 小于 36 mm、姿态误差约 1.62° 以内且全路径逆解通过才可启动。工作台越界拒绝 H，不跨场吸附。这个启动窗口不代表所有极限车位的实体间隙都已验证。

## CAD findings

原件为 AP214 heavy.STEP，SHA-256 为 `f113d804a85603ed840d5b8810a852b2f3777479722aaac246d575d9d414951b`。p 编号按 PRODUCT 顺序。1,083 个色值记录相同，橙、黑、白为显示分色。按装配路径和配合面分组。[转换器](../tools/build_heavy.py)读取 607 个叶实例、2,743,260 个源三角形，剔除唯一悬空的 p80 后保留 606 个实例，简化为 24 组、159,864 个三角形。小件可被简化省略，质量账仍保留。无新增外观网格、台子、桥柱或吊耳，`added_kg = 0.0`。

- **DetachHead** 包含根下 p42、p272 下的 p25、p22、p126 和 p65 子树。p25 是随握把取出的黑色中心管，p22、p126 是与发射器相连的上下连接块。其余 p72 弹舱留车。
- **PitchCradle** 2.46198780007 kg，含白色弹舱、p211 桁架、p280/p333 导轨、p174 止挡及 p201/p236 锁件。**YawCradle** 1.22044975762 kg，含永久回转支承。两组可随各自云台轴运动，均不能拆走。p44/p287 为永久底座轴承面。Frame 为 8.55160607370 kg。
- [逐件账本](../local-models/heavy-budget.json)按实体体积乘假设密度，成品采用单件预算，按平行轴定理合并。碳板 1550、铝 2700、聚合物 1120、复合件 1350、钢 7850 kg/m³。p244 按碳板、p91 轮毂按铝、p84 胶圈按聚合物、p134 与 p222 各按 160 g。p25 按复合件估算，单件占模块质量约 57%，应优先称重。无实物材料、线束或电池补重依据。剔除 p80 后整车估算从 23.14391206940 kg 降至 **22.95391206940 kg**。保留件质量之和与 MuJoCo 总质量一致。收臂、装好、悬架零行程时整车重心为 (−34.7614, −45.7363, 91.3997) mm，装拆时总重心随构型变化。

### Physical estimates

按[模型](../local-models/heavy-model.json)导出的可拆件质量共 **1.65227524052 kg**，14 种、15 件、9,045 个显示三角形。下表按单件克数列出，显示值四舍五入。

| 件号 | 部件 | g | 件号 | 部件 | g |
|---|---|---:|---|---|---:|
| p42 | 握把 | 74.811 | p25 | 中心管 | 933.651 |
| p22 | 下连接块 | 91.323 | p126 | 上连接块 | 37.699 |
| p162 | 摩擦管 | 134.592 | p189 | 测速模块 | 90.000 |
| p240 | 固定板 | 33.642 | p209 | 垫板 | 6.859 × 2 |
| p134 | 无减速箱 3508 | 160.000 | p244 | 电机上固定板 | 21.329 |
| p91 | 轮毂 | 29.917 | p84 | 胶圈 | 27.413 |
| p67 | 开关固定座 | 2.523 | p217 | 微动开关 | 1.658 |

相对 p25 底面基准，重心为 (40.062042, −5.313898, 57.730442) mm。质心惯量按 Ixx、Iyy、Izz、Ixy、Ixz、Iyz 顺序为 (0.00294324028, 0.00798695095, 0.00841183687, 0.00083697505, −0.00053474440, 0.00005848171) kg·m²。

## p42 抓取与路径优化

[OpenCascade 复核](../tools/heavy_dock_cad.py)以云台中立位、车体 FLU 表示。p42 体积形心 (0, −1, 325.195860) mm。横杆沿 X，截面 10 × 10 mm，上下直段长 90 和 70 mm。选取偏向枪口 14 mm 的直段中心 (14, −1, 345.139814) mm，故相对模块的抓点为 (14, 0, 127) mm。沿 X 偏置减小悬臂力矩并为两端圆角留出空间。

两爪绕 p89 轴反向转 0.4198018 rad。对 11 个闭合角度做实体最近距离检查，p27 胶垫张开时每侧净距 26.1496 mm，闭合残隙均小于 0.000011 mm。p7 侧板离握把至少 1.0736 mm，胶垫离 p25 和 p81 分别至少 23.494、18.494 mm。闭合率须超过 97%，轴向偏差小于 3.6 mm，含偏斜的横向和竖向误差分别小于 1.8 和 4 mm，各轴速度小于 0.12 rad/s。偏抓 9 mm 或单爪未合会拒绝转移。

[七轴控制器](../arena/heavy_arm.py)采用几何逆解、冗余前臂方向和分段路径、速度时间分配及 MuJoCo 回放。未训练神经网络。选择 −0.55 rad 对接角，折叠待机 TCP (205, −365, 40) mm。闭爪结束 10.4 s，抬升 13.7 s，槽前 18.6 s，沿槽插入 148 mm 至 19.7 s 锁紧，松爪原路退出后 25 s 收臂。拆卸反向执行。点动和 VR 共用分段通道与限速，见[操作说明](heavy-vr-arm-report.md)。

- 500 Hz 标称关节峰值 2.132 rad/s、34.22 rad/s²，限制 3 和 90。工作台实测 TCP 峰值 0.16930 m/s，限制 0.18。两侧分别加入 (+8, −10) 和 (+8, +10) mm 世界平移及 ±0.006 rad 偏航后均完成装头。
- [原始 STEP 三角网格扫查](../tools/heavy_path_audit.py)按 50 ms 采样，模块到弹舱、桁架、基座、锁件最小距离分别为 25.020、7.214、6.724、2.000 mm。机械臂到永久接收组件最小 15.028 mm，非支承臂段到车架最小 18.261 mm。扫描对非相邻臂段做三角形碰撞检测。开爪转腕时另检查两条上升段的工作台、车架、腕杆和已装模块。采样不能排除两个样本之间的接触，最后入槽的导向和止挡接触单独核查。
- p25 宽度与导向槽均为 100 mm，名义侧隙为零。STEP 中 p22、p126 对 p280 交叠 11.375、25.984 mm³。装配时仅将两件沿局部 Y 平移 +0.150632 mm 对中，网格形状保持原样。实际滑动必须重新校核制造间隙、倒角、挠度及温差。

## 42 mm module and interlocks

水平中位 p162 轴线沿 +X，p189 末端为 (268.72451, −1.230633, 275.639814) mm。弹道跟随偏航和俯仰。折臂侧由偏航相关的俯仰限位保护。源装配只有一套 p84、p91、p134，未镜像增件。仿真仍使用双驱动等效发射模型，未证实实车双轮压缩量、供弹和测速性能。

锁紧同步 RMUL 裁判，拆下恢复 module 禁射。UL3 正赛升级后 450 HP、热容 250、冷却 66/s、限速 16.5 m/s。初始 200 金币，J 每发 10 金币。自由训练 200 发。仿真单发约 15.37 m/s，增加 100 热量，对有效装甲命中 200 HP。只有键鼠模式且机械臂完成归位才放行。

## 装头连接结合部受力分析与实车结构建议

中立位测点为 p25 与永久接收槽的结合基准 (0, −1, 218.139814) mm。[动力学计算](../arena/heavy_dock.py)在 mj_step2 后筛选当前活动 weld 的六行反力，用 mj_mulJacTVec 计算 Jᵀλ，取模块自由关节的局部六分量。装好时约束到俯仰座，夹持时约束到 Gripper 并将力矩平移至 p42 抓点。M 和鉴权 /api/status 的 heavySeats 2、5 显示 dock_load。六分量依次为 Fx、Fy、Fz、Mx、My、Mz。HIGH_LOAD 仅作载荷提示。

工作台为固定支承。闭爪后采用受联锁控制的抓持约束。约束位置在 p42 抓点，按路径更新绕杆的相对角度，夹爪按滚转角修正闭合量来近似胶垫顺应性，七轴为规定运动伺服。夹持载荷来自约束反力，尚未模拟胶垫摩擦滑移、手柄屈服或断裂。grip_friction_demand_n 以 hypot(Fx,Fz) + |My| / 0.0244 估算总摩擦需求，缺少实测夹紧力与摩擦系数，不能据此判定不会滑落。锁紧检查横向含偏航残差 ≤0.20 mm、轴向间隙加倾斜高差 ≤0.10 mm、倾角 ≤0.10°、偏航 ≤0.20°、相对速度 ≤10 mm/s 和角速度 ≤0.05 rad/s。超差保留夹持。驱动折算惯量 0.09 kg·m²，位置和速度增益 38、3.4，均为仿真整定值。碰撞峰值对驱动参数和接触时间敏感。

[500 Hz 仿真测试](../tests/test_heavy_dock_loads.py)的每格为末 200 ms 平均值 / 各分量独立绝对峰值。C 为撞墙段，D 为换向段并包络首次转动，E 为三发段并包络单发。运动段末值不能当作静平衡，峰值也未必同时发生。最后列为建议设计校核目标，尚无实车强度验证。

| 工况 | 轴向 N | 剪切 N | 弯矩 N·m | 扭矩 N·m | 建议安全系数 |
|---|---:|---:|---:|---:|---|
| A 静载 | 16.206 / 16.206 | 0.025 / 0.025 | 0.655 / 0.655 | 0.001 / 0.001 | 静强度 2 |
| B 入槽锁紧 | 16.206 / 16.261 | 0.028 / 3.569 | 0.655 / 0.722 | 0.001 / 0.434 | 保持 2 |
| C 加速、制动、旋转及撞墙 | 15.949 / 143.428 | 11.363 / 257.287 | 1.420 / 22.797 | −0.073 / 18.031 | 防脱 2 |
| D 快速云台换向 | 15.352 / 17.350 | 1.568 / 9.390 | 0.658 / 0.890 | −0.004 / 0.330 | 疲劳 1.5 |
| E 42 mm 发射 | 16.215 / 17.487 | 0.096 / 30.127 | 0.651 / 1.032 | 0.001 / 0.014 | 强度 2 |

- 抓点稳持 16.203 N、0.431 N·m，全程峰值 **17.176 N、0.633 N·m**。首次落座采样为 16.107 N、1.136 N、0.581 N·m、−0.002 N·m。这里测量锁紧反力，无法解析真实碰撞接触压力。
- 加速、Space 制动、旋转和停转的剪切峰值依次为 4.238、12.986、0.541、7.177 N。撞墙最大轴向间隙 0.056 mm，横向偏差 0.1352 mm。单发剪切峰值 30.029 N。静态重力与重心叉乘逐分量校验，静置峰峰值小于 0.002。
- 实车优先试验导入锥面、可更换导向条和承剪销，预紧螺钉保持压合。按历史与本轮较大的两倍撞墙包络分别校核 579.7 N 剪切、49.9 N·m 弯矩、38.9 N·m 扭矩和 332.7 N 轴向力。增大承弯支点跨距，采用自锁机构和独立到位检测防反驱。应测称重、导轨公差、握把根部强度、夹持力和摩擦系数，再用六轴力传感器逐级验证。表中为接口合力和合矩，不能代替各螺栓拉力、局部应力和疲劳计算。

## Wheels, suspension and armor

[左后轮近景](screenshots/heavy/heavy-rear-left.png)显示原装轮毂和悬架。仅移除路径 p290 → p48 → p21 → p80 的履带动力轮，原预算 190 g。源网格实测它离最近的 p208 麦轮外侧加工件 18.50 mm，间隙内没有其他连接件。账本保留 STEP 原始目录与 `excluded` 记录。左后轮外端距轮心从 78.05 mm 回到 39.55 mm。

四个轮组都由 p261、p64、p208、p179 组成，每轮 3,584 个三角形、0.50407020537 kg，绕轮轴转动惯量 0.00143124466 kg·m²。重心沿轮轴向外偏 3.27846 mm，左右镜像，径向偏差小于 0.001 mm。不同滚子相位保留了微小的惯量分量差异。

The two p48/p283 wheel beams carry four p261 **hexroll麦轮** wheels with four p243 M3508 drives, pivot hardware and eight p331 85 mm dampers. The four axles are parallel to Y and have no steering forks. The measured radius is 76.99 mm with a nominal 41 mm width. The single repeated wheel definition does not specify distinct left and right roller constraint models. The simulation assumes an alternating 45° mecanum layout.

| Index | Corner | Export hub x, y, z (mm) | Roller angle | Spring preload (mm) |
|---|---|---|---:|---:|
| 0 | Front right | 248.005, −232.950, −21.651 | −45° | 7.304 |
| 1 | Front left | 215.858, 236.550, −83.696 | +45° | 4.231 |
| 2 | Rear left | −248.005, 232.950, −21.651 | −45° | 7.368 |
| 3 | Rear right | −215.858, −236.550, −83.696 | +45° | 10.690 |

The export shows opposite diagonal travel. For four-point support, carriers and wheels move by ±31.023 mm to the mean hub height −52.673 mm. The ground plane is at −129.663 mm. The fixed belly clears it by 54.50 mm. Each guided beam is approximated by a vertical slide (−18 to +22 mm), 5,600 N/m and 175 N·s/m. The spring preloads exclude the head while it rests on the workbench. They also exclude unsprung loads.

Each torque-limited spherical contact drives one diagonal direction and rolls freely on the transverse axis. For roller sign s, hub (x,y) and radius R, the actuator rate target is `(vx − s·vy + (−y − s·x)·ω)/(√2·R)`. Wheel speed error produces up to 3 N·m per actuator. Separate contact boxes represent rails, belly, side cases, electronics, carriers and payload sections. Splitting the frame and head preserves open space for collision and lidar queries. The original single-box approximation caused a mixed-room corridor regression.

Four p335 AM02 plates measure 141 × 19 × 129.965 mm. Their outward normals tilt 15° upward. Front, right, rear and left centers in mm are (277.4, −4.5, 7.156), (4.5, −272.4, 45.156), (−267.4, 4.5, 7.156) and (−4.5, 272.4, 45.156). The same centers and orientations drive contact geometry, referee surfaces and team fiducials. Disabled seats extinguish their eight LEDs. The training profile uses 400 HP, 100 W and a 60 J buffer.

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
"$CAD_PY" -m tools.build_heavy /path/to/heavy.STEP --dest "$TMP_BUILD/out"
for part in heavy.glb heavy-model.json heavy-budget.json heavy-head-geometry.json; do
  cmp "local-models/$part" "$TMP_BUILD/out/$part" || exit 1
done
"$CAD_PY" -m tools.heavy_dock_cad /path/to/heavy.STEP
uv pip install --python "$CAD_PY" python-fcl==0.7.0.11
"$CAD_PY" -m tools.heavy_path_audit /path/to/heavy.STEP
export RM_ZIG_PYTHON="$CAD_PY"
PY=.venv-Darwin/bin/python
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

* A fresh conversion of the pinned STEP reproduced the GLB and all three JSON files byte for byte. GLB SHA-256 is `41622babb7987ffe7774aada568be876fcd67efe7ec26465a7ebd2212f3ca14d`.
* [Workbench tests](../tests/test_heavy_workbench.py) check both stationary world anchors during driving, return and capture, distant rejection, VR latching, the combined center of mass, both ammunition ledgers and physical hits on a Sentry.
* [Chrome tests](../tests/test_heavy_ui.mjs) exercise a real UL3 mixed room over WebSocket, with no fabricated referee state. The firing image captures the rendered WebGL frame during flight. The other images include the browser HUD.
* [Arm tests](../tests/test_heavy_vr_arm.py) check the calibrated packet path, tracking loss, simulated travel limits, workspace, collisions and seat permissions. These are simulator checks. No physical tracker or robot is required.
* [Mode tests](../tests/test_heavy_modes.py) check each output shaft against the exported frame, six-dimensional TCP rank, clutch wrap, mounted interlocks and the real bridge sharing an authenticated Red 03 browser seat.
