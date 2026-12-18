# Heavy in UL3 mixed rooms

Select **红方 03** or **蓝方 03** (zero-based seats 2 and 5). Press **H** at spawn and keep the chassis beside the workbench. Once the HUD says **已锁紧装头**, press **J** in a match, then **F**. In free training, skip the exchange. In the **O** operator view the first left click both requests pointer lock and starts the launcher.

| Before pickup | After latching and firing |
|---|---|
| [![CAD chassis and detached head resting on the original red workbench](screenshots/heavy/heavy-stowed.png)](screenshots/heavy/heavy-stowed.png) | [![42 mm projectile in flight](screenshots/heavy/heavy-firing.png)](screenshots/heavy/heavy-firing.png) |

## Assembly Zone

[The field](../arena/terrain.py) already contains the 0.403 m high chamfered corner workbenches. The red top spans X −6 to −5.25 and Y 3.55 to 4 m. Blue is rotated by π about the field origin. The head base sits inside that footprint. Its barrel faces into the supply zone. The original Sentry and infantry spawn lanes stay open.

| Team | Bench | Head origin in world metres | Chassis spawn XY | Heading |
|---|---|---|---|---|
| Red | `red_corner` | (−5.43, 3.74, 0.403) | (−4.89, 3.52) | +X |
| Blue | `blue_corner` | (5.43, −3.74, 0.403) | (4.89, −3.52) | −X |

Each side has one bench. Additional Heavies on custom rosters, UL1, UC and custom grids use floor staging at the rear left of their own starting pose. The UC floor follows the field bank. The module has a separate MuJoCo free root. The simulator fixes that root at the support pose until the jaws close, transfers the load via the grasp constraint, then engages the chassis latch. Moving or turning the chassis leaves an unclaimed head fixed in the world. Three.js compensates for interpolated vehicle motion between snapshots.

[The arm](../arena/heavy_arm.py) uses an elbow-up solution with a compensating swivel around the magazine. It approaches the existing p84 rubber rim from the side, lifts above the crossing, lowers onto the p44/p287 bearing at (0, 0, 0.05813981443) m and withdraws. **H** takes 21 seconds at 500 Hz. Capture occurs at 10.3 seconds and latching at 19 seconds. The reverse sequence returns the module to its original support. A distant request leaves ownership unchanged. Return to the same position and heading to re-engage. See [VR and keyboard controls](heavy-vr-arm-report.md).

[Pickup](screenshots/heavy/heavy-assembling.png) · [Mounted](screenshots/heavy/heavy-mounted.png) · [Workspace](screenshots/heavy/heavy-workspace.png) · [Operator HUD](screenshots/heavy/heavy-operator.png)

## 42 mm module and interlocks

Previously a zero-speed, zero-heat seat override survived launcher integration, and the physical latch never notified the match referee. [World](../arena/world.py) now initializes a formal UL3 Heavy with the [RMUL Heavy profile](../arena/rmul.py). A physical latch transition at the workbench synchronizes `installed` in that same physics step. The armed profile has a 450 HP cap, 250 heat, 66/s cooling, 16.5 m/s speed limit and 50 W drive limit. Supply healing still governs current HP. Detaching restores the module lock. Speed, heat, life state and ammunition checks remain independent.

* Formal UL3 starts with 100 HP, no rounds and 200 team gold. **J** spends 10 gold for one large round at an active friendly supply zone, including in operator view. Latching grants no ammunition.
* Free training starts with 200 rounds and uses the [training profile](../local-models/heavy-shooter.json). Both modes inhibit the feed and turret while unlatched.
* A short trigger request survives friction-wheel spin-up until the first debit or timeout. The wheels target 4,900 rpm. Release requires 4,890 rpm. The projectile is 42.5 mm in diameter and weighs 44.5 g. Measured speed is about 15.37 m/s. Each shot adds 100 heat and an effective armor hit deals 200 base damage.
* The mounted renderer separates the yaw frame from the moving pitch assembly at the exported index boundary. The p19/p173 shaft and p162 bore define the pitch pivot and the bore offset. Unmounted operator and RGB cameras use the chassis. Mounted views use the turret.

## CAD findings

The SolidWorks 2026 AP214 export calls the root **底盘放大版** (p290). It contains the wheel assemblies, chassis, a real articulated arm through J7, a gripper and a complete upper assembly. The export gives a single pose. It supplies no detachable constraint, alternate stow pose or transfer sequence. Product IDs here are zero-based indices in STEP product order.

- Source SHA-256 `f113d804a85603ed840d5b8810a852b2f3777479722aaac246d575d9d414951b`.
- The [inventory and mass ledger](../local-models/heavy-budget.json) covers 2,740,373 STEP entities, 338 products (53 assemblies and 285 unique parts), 680 occurrences including the root, and 607 leaf instances. Each catalog entry has its source name, count and child IDs or part volume and tessellation count. The `instances` ledger maps mass contributions to occurrences and rigid groups.
- Source lengths are millimetres and angles are radians. The vehicle uses metres, +X forward (p225 front plate, p295 rear), +Y left and +Z up. With the deck axis p205 as the XY reference and the export's vertical datum, the transform is `(-z, -x, y) × 0.001 − (-1.25, 0.086034205, 0)`.
- In that frame the original pose spans **(−338.015, −298.395, −160.601) to (324.944, 311.000, 626.396) mm**. For this independent check, the six occurrences within 1 mm of an outer face (products 5, 80, 261 and 335) were transformed into vehicle coordinates and bounded with OpenCascade `BRepBndLib.AddOptimal`, with triangulations and shape tolerances disabled. The ledger records the original 2,743,260-triangle mesh bounds at 0.22 mm deflection, before simplification or levelling. The greatest mesh-to-B-rep extent difference was 0.064 mm.
- All 1,083 RGB declarations carry the same pale alloy finish. The builder preserves that finish on metal and adds dark composite, rubber, teal and gold accents for legibility. Team markings and numbers are per-seat overlays.

### Physical estimates

The STEP geometry does not determine the mass of purchased or hollow components. OpenCascade integrates positive, closed solids before mesh reduction. [The builder](../tools/build_heavy.py) assigns material densities in kg/m³ (steel 7,850, aluminium 2,700, carbon 1,550, polymer 1,120, composite 1,350) and explicit unit masses for motors, wheels, battery, electronics and other purchased assemblies. Purchased units are counted once per occurrence. Selected housings and surface-only units use box moments. Assembly overlaps are retained. These are simulation estimates without scale or load-cell validation.

| Configuration | Mass (kg) | CoM (mm) | Inertia at CoM (kg·m²), xx, yy, zz, xy, xz, yz |
|---|---:|---|---|
| Original export | 22.68785 | −30.051, −10.348, 72.261 | 0.887101, 0.921086, 1.116566, −0.012218, 0.062647, 0.008000 |
| Levelled, arm parked, head latched | 22.68785 | −56.701, −31.937, 90.714 | 1.061316, 0.967112, 1.221619, −0.042839, 0.093484, 0.104548 |

The [GLB](../local-models/heavy.glb) contains 155,676 reduced STEP triangles in 17 groups. Every mesh comes from a CAD occurrence. Added mass is **0.0 kg**. There is no HeadDock group, second stand, arm bridge or pickup lug. The unladen chassis is 17.701199 kg and the head is 4.986649 kg. The [local group properties](../local-models/heavy-model.json) use rotated tensors and the parallel-axis theorem. The articulated gimbal and launcher masses and first moments are deducted from the head. The four wheel spin proxies carry their original mass with the eccentric first moment assigned to the corresponding carrier.

The STEP supplies one pose. Joint frames, the straightened compound J4 link, joint stops, collision hulls, grip, brake and reversible route are simulator fits. The two compensating rotations use the existing link meshes. The support and gripper constraints prescribe the transfer. The simulation does not predict rubber slip or real gripper load capacity.

## 装头连接结合部受力分析与实车结构建议

**优先验证孔位分度、锁止抗拔和撞墙后的保持能力。** 车头重心偏离轴线，静止时结合面就需要抗弯。急停比发射产生更大的弯矩。本次最严苛的载荷来自单轮先撞墙。以下为仿真设计输入，缺少材料、预紧力、接触刚度和实车载荷谱，无法据此判定实物合格。

### STEP 配合面与力的作用点

用 [OpenCascade 检查工具](../tools/heavy_dock_cad.py) 读取原 STEP 实体，在车体 FLU 系中以 `dock_m = (0, 0, 0.05813981443) m` 为力矩原点。p44 传动轮上沿为外径 110、内径 60、厚 5 mm 的圆环。p287 云台底板中心孔径 55 mm。两件均有 Ø80 mm 分度圆上的 8 个 Ø4 mm 通孔。上板 Ø8 mm 沉孔深 4 mm，**孔周承压台阶仅厚 1 mm**，需优先校核拉穿和局部弯曲。两件的内孔尺寸不能证明存在定心止口。

导出姿态下最近孔心相距 **11.577 mm**，两平面有效交集 6,474.82 mm²。下环相对上板绕 +Z 转 **+16.640803°**（模 45°）后，孔心最大残差小于 0.000001 mm，交集面积 A = 6,575.35 mm²，形心在轴线上，Ix = Iy = 6,470,186 mm⁴。模型假设下环预先完成分度，未给 STEP 加入旋转执行器、销或快锁，也未修改任何三角形。取消预分度时联锁拒绝接合。实车要先核实这组孔的用途、下环可转范围与回零基准。原图没有给出快拆锁紧机构或预紧参数。

车头估算质量 4.986649 kg，零位重心相对结合面中心为 (−63.603, −1.523, +207.428) mm。水平时重力 48.919 N，弯矩 3.112 N·m。实测停车姿态存在约 0.15° 悬架倾角，按当前姿态旋转重力后分别检验三轴力与三轴力矩，容差为 0.02 N 和 0.007 N·m。

### 测量与接合联锁

[动力学实现](../arena/heavy_dock.py) 在每次 `mj_step2` 后、姿态投影前，按席位和活动 weld ID 隔离 6 行约束反力。通过 [MuJoCo 约束方程](https://mujoco.readthedocs.io/en/stable/computation/index.html) 和 [mj_mulJacTVec](https://mujoco.readthedocs.io/en/stable/APIreference/APIfunctions.html#mj-muljactvec) 计算 Jᵀλ。取车头自由关节的平动力并转到车头局部系，转动分量已关于结合面中心。锁紧时读取车架对车头的反力。夹持时仅启用抓取约束，将力矩平移到 p84 抓点 (105, −77, 238) mm，公式为 M抓 = M底 − r抓 × F。它反映夹爪承担的外载，不能推算夹紧力、电机扭矩或单颗螺栓应力。

- 工作台支承阶段车头固定在世界坐标。夹持期间七轴伺服及云台运输锁与负载共同求解，避免机械臂在求解时自由下落。取放时随末端接近支承面，在 125 至 50 mm 范围内平滑增加悬架阻尼，最高附加 1,800 N·s/m。UC 斜坡另启停车阻尼。仅在装配过程启用，逐步求解后还原。这些是控制假设，实车需测量验证。
- **H、键盘和 VR 共用联锁**。切换前检查实际位姿和相对速度。横移加孔圈相位误差 ≤0.20 mm，轴向间隙绝对值加外缘倾斜高差 ≤0.10 mm，倾斜 ≤0.10°，偏航 ≤0.20°，相对速度 ≤10 mm/s，角速度 ≤0.05 rad/s。超差保持夹持，禁止裁判确认。6 mm 抓取窗口仅适用于夹爪。
- 采用互斥的软焊接约束，`solref=.004 1`、`solimp=.9999 .9999 .001`、`torquescale=3`。每步求解后恢复规定姿态。首步的落座载荷是接合反力，模型没有单独求解表面微观接触、螺栓变形或橡胶滑移。装头过程中未检出工作台穿透（容差 0.0001 mm），投影前锁紧段最大轴向和横向残差分别为 0.000468、0.000036 mm。撞墙时对应值为 0.09891、0.03584 mm。软约束存在有限残差。
- 发射时按实际出膛速度在发射器咬入点沿膛线反向施力。取匀加速行程 142 mm，15.37 m/s 对应约 18.48 ms、0.684 N·s。末步按剩余时间加权。测试核对线冲量和角冲量，脉冲形状仍需实测标定。

### 五类工况与设计目标

[复现实验](../tests/test_heavy_dock_loads.py) 在 UL3 混编房执行工作台装头，其余使用 UL3 西侧直道上的单车，预装后先稳定 1.4 s。500 Hz 原始样本，无滤波。每格为 **末 200 ms 均值 / 全段绝对峰值**。轴向压紧为正，扭矩按右手定则，剪切和弯矩取平面合量。瞬态段末均值表示该窗口的工况，停车及撞后恢复行给出稳态对照。各列峰值可能来自不同时刻。安全系数为建议的初筛目标，待实测载荷谱和材料许用值复核。

| 工况 | F_axial (N) | F_shear (N) | M_bending (N·m) | M_torsion (N·m) | 安全系数目标 |
|---|---:|---:|---:|---:|---|
| A 静止 | 48.907 / 48.907 | 0.125 / 0.125 | 3.137 / 3.137 | −0.00055 / 0.00055 | 静强度 2 |
| B 工作台转运后落座至收臂 | 48.905 / 53.241 | 0.129 / 0.946 | 3.121 / 3.607 | −0.00033 / 0.091 | 夹持与抗拔 2 |
| C 全速加速 | 48.891 / 48.992 | 1.584 / 11.619 | 3.423 / 5.683 | 0.027 / 0.060 | 静强度 2 |
| C 空格急停 | 48.908 / 53.001 | 0.045 / 39.463 | 3.111 / 11.329 | −0.003 / 2.058 | 静强度 2 |
| C 快速自旋 | 48.901 / 48.925 | 1.799 / 2.076 | 3.815 / 3.827 | 0.042 / 1.262 | 静强度 2 |
| C 自旋急停 | 48.907 / 51.229 | 0.138 / 12.898 | 3.137 / 7.286 | −0.004 / 7.889 | 抗扭 2 |
| C 撞墙，入射 1.585 m/s | 51.665 / 182.419 | 27.108 / 734.865 | 11.275 / 304.686 | −0.233 / 207.362 | 防脱 2 |
| C 撞后恢复 | 48.907 / 71.797 | 0.127 / 119.301 | 3.137 / 48.611 | −0.00058 / 18.009 | 防脱 2 |
| D 双轴快速转动 | 48.530 / 52.255 | 1.441 / 3.152 | 5.174 / 5.468 | −0.00022 / 0.872 | 强度 2，疲劳 1.5 |
| D 双轴反转 | 48.728 / 52.201 | 0.422 / 4.660 | 3.108 / 6.042 | 0.005 / 1.271 | 强度 2，疲劳 1.5 |
| E 单发 | 48.895 / 51.363 | 3.213 / 25.918 | 3.844 / 7.183 | 0.080 / 0.176 | 强度 2 |
| E 连发三次，间隔 308 ms | 48.982 / 51.437 | 0.333 / 26.127 | 3.133 / 7.226 | 0.00044 / 0.177 | 强度 2，疲劳 1.5 |

从 0.403 m 工作台起吊到锁紧前，底座载荷为零。夹爪在抓取后 0.9 至 1.1 s 平均承担 48.808 N、8.962 N·m，全程峰值 **59.744 N、11.058 N·m**。末端最高速度 0.1732 m/s。首次落座采样为 53.241 N、0.647 N、3.460 N·m、−0.091 N·m。静置一秒四项峰峰值均低于 0.002（对应单位），未见持续振荡、非有限值或求解警告。

撞墙弯矩和扭矩峰值出现在前轮首次接触，剪切峰值晚 12 ms。只将轮胎接触时间常数从 4 改到 6、8 ms 做灵敏度检查，剪切峰值从 735 降至 624、537 N，弯矩从 305 降至 193、134 N·m。只改变焊接转动权重 1、3、6，弯矩为 308、305、304 N·m。生产参数保留 4 ms 和权重 3。**碰撞峰值对接触柔度高度敏感**，不宜直接作为实车额定值。

### 结构建议与验证顺序

1. **定心和防反驱。** 先用半角 30° 至 45° 的短锥面导入，再以端面硬限位和独立分度键定位。校核摩擦、污物和温差下的退出力。采用过中心锁扣配机械棘爪或保险销，断电保持。分别检测到位、锁止和卸载，只有夹爪已承载且车体停稳才允许解锁。
2. **预紧和抗拔。** 理想平面线性压强分布的核心半径 k = I/(A·55) = 17.89 mm，远小于约 63.62 mm 的重心偏距。静止时 p_min = F/A − M·55/I ≈ −0.019 MPa，提示无预紧会局部张开。全接触的附加压紧力下界约 M/k − F = 126 N。若只靠预紧保持两倍撞墙弯矩下全贴合，忽略重力需要约 34 kN。此值只说明方案代价，不能用来设定拧紧扭矩。若采用有效力臂 80 mm 的抗拔力偶，受拉侧合计约需承受 2 × 304.686 / 0.080 = **7.62 kN**，需复核偏载、撬力、台阶拉穿和背板加固。
3. **剪切和扭转。** 用专用定位销或键承担横向力和扭矩，紧固件维持预紧。若在半径 40 mm 上布置两个对置销并理想均载，保守叠加两项峰值，每销按 2 × (735/2 + 207.36/0.080) ≈ **5.92 kN** 初筛。另验单销先接触、孔壁挤压、边距撕裂及销弯曲。不能默认现有薄壁 Ø4 孔可承受此力。可参考 [NASA-STD-5020A 关于剪切传力和防松的设计方法](https://www.nasa.gov/wp-content/uploads/2018/01/nasa-std-5020a_w-chg_1_nasa_fastener_standards.pdf#page=36)，本项目未按该标准认证。
4. **刚度和验证。** 以两倍急停弯矩下相对转角 ≤0.10° 为建议目标，结合部转动刚度至少约 13.0 kN·m/rad。先做带预紧和间隙的非线性接触分析，再用六维测力台、位移计和螺栓预紧测量复核静载、反复装拆、急停及连发疲劳。最后在防护工装上逐级验证冲击、防脱和断电保持。碰撞与疲劳验算应使用同一时刻的六分量历程，并复测预紧损失和永久变形。

### 复现和现场查看

在 **M** 面板查看夹持载荷或结合部轴向、剪切、弯矩和峰值。鉴权后的 `/api/status` 返回 `heavySeats["2"].dock_load` 和 `heavySeats["5"].dock_load`。其中 `wrench` 与 `grip_wrench` 按 Fx、Fy、Fz、Mx、My、Mz 排列。结合部峰值从本次锁紧开始累计，夹爪峰值随重置清零。设 W 为车头重力，轴向绝对值超过 2W、剪切超过 W、弯矩超过 2W × 0.064 m 或扭矩绝对值超过 W × 0.040 m 时显示 `HIGH_LOAD`。这些是操作提示阈值，不能代替结构强度判断。

在仓库根目录分别使用已安装 OCP 的 CAD 环境和仿真环境运行以下命令。

```sh
python -m tools.heavy_dock_cad ../Heavy-CAD/heavy.STEP
HEAVY_LOAD_REPORT=1 .venv-Darwin/bin/python -m unittest -v tests.test_heavy_dock_loads
```

## Wheels, suspension and armor

The two p48/p283 wheel beams carry four p261 **hexroll麦轮** wheels with four p243 M3508 drives, pivot hardware and eight p331 85 mm dampers. One p80 toothed wheel is present at the left rear. The four axles are parallel to Y and have no steering forks. The measured radius is 76.99 mm with a nominal 41 mm width. The single repeated wheel definition does not specify distinct left and right roller constraint models. The simulation assumes an alternating 45° mecanum layout.

| Index | Corner | Export hub x, y, z (mm) | Roller angle | Spring preload (mm) |
|---|---|---|---:|---:|
| 0 | Front right | 248.005, −232.950, −21.651 | −45° | 5.160 |
| 1 | Front left | 215.858, 236.550, −83.696 | +45° | 2.639 |
| 2 | Rear left | −248.005, 232.950, −21.651 | −45° | 6.025 |
| 3 | Rear right | −215.858, −236.550, −83.696 | +45° | 9.129 |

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
"$PY" tools/check_live_ui.py
# Optional recapture
HEAVY_SCREENSHOTS=1 "$NODE" --test tests/test_heavy_ui.mjs
```

### Verification results

* A fresh conversion of the pinned STEP reproduced the GLB and all three JSON files byte for byte. GLB SHA-256 is `e77c8b27a3c9de667a4e492b58e33644b2eb7fbc8a2bfce35a864a6809812b02`.
* [Workbench tests](../tests/test_heavy_workbench.py) check both stationary world anchors during driving, return and capture, distant rejection, VR latching, the combined center of mass, both ammunition ledgers and physical hits on a Sentry.
* [Chrome tests](../tests/test_heavy_ui.mjs) exercise a real UL3 mixed room over WebSocket, with no fabricated referee state. The firing image captures the rendered WebGL frame during flight. The other images include the browser HUD.
* [Arm tests](../tests/test_heavy_vr_arm.py) check the calibrated packet path, tracking loss, hard stops, workspace, collisions and seat permissions. These are simulator checks. No physical tracker or robot is required.
