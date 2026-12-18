# 从标注装配体到仿真车辆

## 先跑通仓库里的样例

在项目根目录激活仿真 Python 3.12 虚拟环境。下面用仓库已有的哨兵网格验证旧节点名、轮序、轴向和质量能否复用。前两步只在本机执行。上传前按 [VS Code 指南](../deploy/vscode/README.md)启动独立调试房间，将示例端口 18765 换成实际空闲端口。

```sh
python tools/rmsim_cli.py import-cad local-models/sentry.glb --manifest profiles/cad-import-example.json --controller profiles/demo.rmcar.json
python tools/rmsim_cli.py check local-models/custom/sentry-demo
python tools/rmsim_cli.py flash local-models/custom/sentry-demo --url http://127.0.0.1:18765 --seat 0 --run-check
```

若只要模型，省略 `--controller`。已安装在房间主机时可直接刷写 `custom:sentry-demo`，也可以在车型或混编席位选择器中切换。上传后可在浏览器检查四轮与悬挂运动。首次换车型会重建物理世界并开始新局。控制器和参数的同车型调试步骤见 [VS Code 指南](../deploy/vscode/README.md)。

## 导出前的三项约定

1. **固定基准。** 选择机械零位，四轮接地，锁定载荷和转向初始角。车身坐标用 FLU，X 向前、Y 向左、Z 向上。可选 `Y_UP` 适用于 X 向前、Y 向上、Z 向右的文件，导入时转换为 `(x, -z, y)`。坐标系与 glTF 查看器的显示朝向可能不同，请检查轮心象限。
2. **保留装配结构。** 在 SolidWorks 另存装配体为保留产品名称与实例位置的 STEP AP214/AP242。在 Fusion 360 或 Onshape 导出装配体或静态 glTF 时保留独立组件、命名与层级。经中间软件转 GLB 后重新检查节点树。避免合并为单个无部件名的网格、变形蒙皮、动画、稀疏属性或压缩扩展。只有三角网格参与导入。
3. **核对长度与质量。** glTF 默认米，网格坐标和节点平移都以毫米写入时才设 `units: "mm"`。STEP 由 OCP 处理文件单位并转换到米。旁注所有长度均用米，质量用 kg。建议实测带电池、负载和轮组的整车质量，记录各角轮径与实际静挠度。

## 方案 A　按零部件或节点名标注

使用下列大写名称即可免写旁注。导入器也接受相同字母的小写形式。多层装配优先使用最靠近叶节点的明确角色。同角色的多个几何体一起计算。

| 角色 | 要求 | 导入含义 |
| --- | --- | --- |
| `CHASSIS` 或 `FRAME` | 至少一件 | 结构实体，合并包围盒作为车身碰撞箱 |
| `WHEEL_FR`、`WHEEL_FL`、`WHEEL_RL`、`WHEEL_RR` | 四角各一组 | 含胎面和随轮旋转的部件，轮心取该组几何包围盒中心 |
| `CARRIER_FR`、`CARRIER_FL`、`CARRIER_RL`、`CARRIER_RR` | 可选 | 同角的悬挂滑块，随轮升降，质量计入该角非簧载质量 |
| `STEER_FL`、`STEER_RR` 等 | 可选 | 同角转向叉并入 Carrier，标记该轮可转向 |
| `TURRET_YAW`、`TURRET_PITCH` | 可选 | 上装按导出姿态固定，参与车架显示、质量和惯量计算，通用车未生成独立云台关节 |
| `LIDAR_ODIN1`、`CAMERA_MAIN` | 可选 | 挂点原点与朝向写入外参。相机局部 +X 为观察方向，+Z 为上方。可用无网格叶节点标明光心 |
| `ARMOR_FRONT`、`ARMOR_RIGHT`、`ARMOR_REAR`、`ARMOR_LEFT` | 可选 | 各面装甲板包围盒。无独立板时按车壳对应面近似 |

四角索引固定为 0 右前、1 左前、2 左后、3 右后。未标注的实体按固定载荷处理，转动件必须明确标注。机械人员应确认同一角色下没有混入地面、支架或临时工装。给每角的轮毂、电机和非旋转轴承划分正确的刚体组尤其重要。

```sh
python tools/import_cad_robot.py ./robot.glb --id test-v1 --controller ./drive.cpp
```

## 方案 B　旁注 robot.manifest.json

若已有稳定的零件号，可以不改 CAD 文件。完整字段见 [JSON Schema](../profiles/cad-manifest.schema.json)，可运行样例见 [哨兵映射](../profiles/cad-import-example.json)。下面演示使用已有名字、正则和空间范围混合选择。

```json
{
  "schema": "rm.cad-manifest.v1",
  "id": "prototype-v2",
  "name": "二号底盘",
  "axes": "FLU",
  "units": "m",
  "drive": "mixed_swerve",
  "mass_kg": 16.2,
  "roles": {
    "CHASSIS": "主梁",
    "WHEEL_FR": {"regex": "RF-Tire-[0-9]+"},
    "WHEEL_FL": {"bbox_m": [[0.14, 0.14, 0.03], [0.24, 0.24, 0.09]]},
    "WHEEL_RL": "后左轮",
    "WHEEL_RR": "后右轮"
  },
  "steer_corners": ["FL", "RR"],
  "radii_m": {"FR": 0.06, "FL": 0.06, "RL": 0.06, "RR": 0.06},
  "spin_axes": {"FR": [-1, 1, 0], "RL": [-1, 1, 0]},
  "density_kg_m3": {"default": 1050, "CHASSIS": 2700},
  "suspension": {"spring_n_per_m": 3600, "damping_ns_per_m": 120, "travel_m": 0.035},
  "controller": "drive.wasm"
}
```

```sh
python tools/rmsim_cli.py import-cad ./robot.step --manifest ./robot.manifest.json
```

- `roles` 的键是标准角色。值可为区分大小写的原名、Python 正则全匹配或 `bbox_m`。选择框覆盖部件包围盒中心，使用轴向与单位转换后、自动平移前的坐标。避免边界重合与多重匹配。显式映射覆盖该角色的命名约定。未匹配的映射会导致导入失败。
- `drive` 可选 `omni`、`mecanum`、`mixed_swerve`。默认全向轮，有转向标记时自动选混合舵轮。混合轮组未指明舵角列表且没有 STEER 标注时采用 FL、RR。水平 `spin_axes` 按右手定则，内部自动归一，正滚动方向为轮轴叉乘 +Z。麦轮默认轴向 +Y，驱动力按 X 形滚子近似。转向以轮心垂线为轴，按 8 rad/s 限制等效驱动方向的变化，未模拟转向节偏置、伺服电机力矩或轮胎侧偏。
- `controller` 相对旁注文件解析。仅使用可信的本地 C/C++ 源码、`.wasm` 或 `.rmcar.json`。显式 `--controller` 优先。绑定现成组合包时沿用其速度上限、加速度和力矩限制，簧载质量、弹簧、阻尼和名称由新车覆盖。浏览器 Worker 使用现有 drive.h ABI，房间不会编译源码。
- `--id` 优先于旁注 `id`，再回退到小写文件主名。限 1–32 个小写英文字母、数字、下划线、短横线，首字符为字母或数字，排除保留设备名。相同包可重复注册，内容变化请用新的 ID，便于按席位回滚。可通过 `--output-root` 指向临时父目录。
- STEP 需要可选 OCP。在导入所用的虚拟环境中执行 `uv pip install cadquery-ocp-novtk==7.9.3.1.1`。无该依赖时可先导出 GLB。独立 `.gltf` 支持内联 base64 以及同目录或子目录的 `.bin`，不读取远程 URI。服务端只接收转换产物。

## 导入结果与验收

默认路径是 `local-models/custom/<id>/`。包目录由导入器暂存、完成校验后一次发布。请保留原始 STEP、网格和旁注用于版本追溯，向房间传递下列生成物。

| 文件 | 验收重点 |
| --- | --- |
| `model.json` | `rm.cad.v1`，整车与簧载部分各自的质量、质心、关于自身质心的 3×3 对称惯量矩阵，轮组、悬挂、车体碰撞箱、传感器和装甲标注，源 CAD 主文件、生成的 GLB 和可选控制包的 SHA-256 |
| `model.glb` | 无外链静态三角网格。Frame 的顶点在车体坐标中，Wheel0–3、Carrier0–3 的顶点相对各自轮心，节点平移只应用一次。未提供支架时保留空 Carrier 节点 |
| `controller.rmcar.json` | 可选的 rm.car.v1 组合包。检查控制器 ABI、速度上下限和制动归零 |
| `validation.json` | 检查质量闭合、质心支承、接地误差、调平量、车身离地间隙、包围盒间隙、惯量特征值和警告。服务端会重新计算报告 |

**几何。** XY 原点取四个轮心平均值，Z 原点取四个接地高度均值。轮径默认取该组竖直尺寸的一半。每轮和对应 Carrier 沿 Z 轴一同移动 `level_delta_m`，使轮心高度等于半径。任一角偏差超过 20 mm 会中止导入。轮组保守扫掠包围盒与车体的间隙为负时报告警告，需在 CAD 中检查行程两端与转向极限。包围盒可能覆盖实际空腔，仅凭该警告不能确定零件发生干涉。窗口中看到的原网格与物理碰撞代理不同，物理侧采用弹性滑块、球形滚动接触和等效轮轴。

**质量与惯量。** STEP 采用 OpenCascade 实体体积、质心和惯量。封闭三角网格按有向四面体积分，开放或退化曲面回退到包围盒估算。各件按密度计算，再用平行轴定理合成。指定 `mass_kg` 时按整车称重等比校正各件质量与惯量。只提供密度时采用体积计算值，未指定材质的部件按 1000 kg/m³ 估计。两者都缺省时统一归一到 16 kg。默认值便于冒烟测试，进入台架对比前应补充实测值。转向叉与悬挂支架并入非簧载质量，运行时轮子的转动惯量由等效球体近似。

**悬挂。** 沿用 CartProfile 的范围，簧载部分 6–30 kg，每角非簧载部分 0.025–6 kg。单轮弹簧刚度 1500–8000 N/m，阻尼 30–400 N·s/m。单侧行程为 `travel_m`，默认 ±40 mm。令 `x = 簧载质量 × 9.81 / (4 × 单轮刚度)`，要求 `x ≤ 30 mm`。默认预压长度为 x，估算静挠度为 `x - preload_m`，应在行程内并保留离地间隙。若标注来自卸载姿态，可将预压改为 0，再核对加载后的实测高度。

**传感器。** `CAMERA_MAIN` 同时设置 MuJoCo 本机相机和 Three.js 驾驶视角。未标注时采用车体坐标 `[0.12, 0, 0.26]` m，朝正前。手动请求 `odin1` 点云和深度图时使用 `LIDAR_ODIN1`，未标注则取雷达配置的默认挂点。这些安装参数不能替代实测标定，也不会开放标准样车和哨兵专属的自主导航入口。

**验收顺序。** 先看报告与告警，再进行 128 组控制器自检。以低速直行、侧移、原地旋转、制动验证方向，记录静态悬挂行程和速度响应。比较实车称重与轮心标高后再调参。哨兵示例只复用现有 GLB 的机械和显示信息，内置哨兵的专用控制、感知标定、裁判能力和上装关节仍由原车型提供。
