# 四轮样车与底盘控制程序

使用[过洞步兵](../docs/generation-1.md)时可直接按 M 查看四路行走遥测。以下单席参数入口供标准和重载样车使用。

选择驾驶席、停稳，打开场地菜单中的「本席车辆」。选择「轻型底盘」即可用键盘试车，也可通过「选择本地文件」载入自己的配置。核对参数后点「应用到本席」。车辆保留当前位置，其他席位和本局计时不变。

| 入口 | 文件 | 作用 |
|---|---|---|
| 本席车辆 | [import-example.json](import-example.json) | 只设置质量、悬挂、运动上限、加速度和每轮扭矩 |
| 本席车辆 | [demo.rmcar.json](demo.rmcar.json) | 一次载入轻型底盘和[队内移动按键计算](control/team.cpp) |
| 控制程序 | `.wasm` | 为当前底盘单独加载已编译的运动代码 |

组合包使用 `rm.car.v1` 格式，`vehicle` 保存底盘参数，`wasm` 保存 Base64 编码的 WebAssembly 模块。通过上述浏览器本地入口加载时，服务器只接收经校验的底盘参数和运动指令，模块在当前电脑的浏览器 Worker 中运行。底盘 JSON 复用下述四轮结构，不解析任意 CAD、URDF 或 MJCF。

开发机使用 [VS Code 或 CLI 刷写](../deploy/vscode/README.md)时会把组合包交给房间校验。控制器跟随席位，通过鉴权接口分发给驾驶员浏览器。若需改变四轮几何，请先按 [CAD 标注规范](../docs/cad-annotation-spec.md)生成自定义车型包。切换车型会为全场重开一局并保留座位。

## 内置车辆与自定义参数

内置两套独立的模拟配置，单位为国际单位制。外形、轮径、相机和键盘语义相同，便于只对比质量与悬挂变化。以下数值用于演示，未经实车标定。

| 名称 | 车身质量 | 四轮合计 | 整车质量 | 单角弹簧刚度 | 单角阻尼 |
|---|---:|---:|---:|---:|---:|
| sample | 14 kg | 2.2 kg | 16.2 kg | 3400 N/m | 116 N·s/m |
| heavy | 22 kg | 2.2 kg | 24.2 kg | 4200 N/m | 190 N·s/m |

按名称加载内置样车时仅支持 `sample` 和 `heavy`。自定义底盘通过 `parse_vehicle` 校验 JSON 对象。旧版配置只需填写前三项，另需满足静态压缩量限制。

- `chassis_mass_kg` 是悬挂以上的车身质量，范围为 6 到 30 kg。
- `spring_n_per_m` 是单角悬挂弹簧刚度，范围为 1500 到 8000 N/m。
- `damping_ns_per_m` 是单角悬挂线性阻尼，范围为 30 到 400 N·s/m。
- 静态弹簧压缩量按车身重量除以四倍单角刚度估算，不能超过 30 mm。行程上限是 40 mm，保留至少 10 mm 余量。

可选字段、单位、范围及默认值见[底盘运动定义](../docs/vehicle-import.md)。轻型底盘示例整车质量为 14.2 kg，平移合速上限为 1.5 m/s，角速度上限为 2.4 rad/s。标准键盘下 W 的目标为 0.75 m/s，Shift + W 为 1.5 m/s。控制程序输出采用 m/s 和 rad/s，客户端按本席上限归一化并限幅。提高配置上限不会自动放大程序写入的速度。

## 编译自己的控制程序

参考 [drive.h](control/drive.h) 和 [comfort.cpp](control/comfort.cpp)，在 C++ 入口实现 `Motion update(const Input &in)`。在项目根目录用已配置 Zig 0.13.0 的项目 Python 执行。其他环境的编译器设置见[电脑端指南](../docs/desktop.md)。

```sh
python -m tools.build_drive profiles/control/ethercat.cpp \
  --vehicle profiles/import-example.json --output my-car.rmcar.json
```

省略 `--vehicle` 时将输出文件改为 `.wasm`。已有模块时也可以运行 `python -m tools.pack_vehicle profiles/import-example.json my-drive.wasm --output my-car.rmcar.json`。模块限 256 KiB，不能导入宿主函数。

入口使用 `.cpp` 或 `.cc`。每个额外源码文件用一个 `--unit` 指定，每个头文件目录用一个 `-I` 指定。构建工具分别按 C11 和 C++17 编译再链接。从 C++ 调用 C 函数时要声明 C 链接。只编译可信、可独立运行的运动算法，依赖操作系统、设备或完整固件的工程需要先分离运动代码。

- [C 板接入指南](../docs/cboard.md)提供[离线组合包](cboard.rmcar.json)及用 `--unit` 链接上游全向底盘 C 源文件的完整命令。示例包使用独立回调，上游算法需在本地另行编译。
- [EtherCAT 工程接入指南](../docs/ethercat.md)提供[离线组合包](ethercat.rmcar.json)及 2 ms 虚拟周期、反馈和失效测试。示例不连接真实总线。原工程各版本的测试范围和已知限制见[源码诊断](../docs/native-motion.md)。

## 模型约定

车体局部坐标为 X 向前、Y 向左、Z 向上。轮接触半径 70 mm，前后轮心距 390 mm，左右轮心距 330 mm。每角一根滑动悬挂和一个球关节，在球形接触上沿 45° 驱动轴施加扭矩，横向滚动自由。模型不逐片模拟辊子。相机固定在车体局部坐标 (0.16, 0, 0.21) m，向下 8°，垂直视场角 65°。样车重力补偿只近似降低坡面滑移。

在 Python 中，内置配置使用 `profile = load_profile('heavy')`，自定义配置使用 `profile = parse_vehicle(raw)`，其中 `raw` 是解析后的 JSON 对象。将同一份配置传给 `body(i, spawn, profile)` 和 `Cart(model, i, profile=profile)`，让建模和驱动使用相同参数。未指定时使用 `sample`。

## 离线验证

在项目根目录执行。运行 C++ 比较工具需本地存在原始工程路径和支持 C++17 的编译器。运行样车和普通物理测试无需原始工程。

```sh
python -m unittest discover -s tests -p test_profiles.py
python -m unittest discover -s tests -p test_vehicle_pack.py
python -m tools.compare_input --control-dir ../rm-ecat/control --output results/compare-input.json
python -m tools.drive_check --output results/drive.json
```

`compare_input` 只在临时目录编译审核过的六行移动表达式，读取本地代码的键码和两项速度上限，穷举 WASD、Q、E、Shift 共 128 种组合。它比较平移归一化及转向速度目标，未覆盖设备输入、键盘事件时序、加速过程或整车闭环。原表达式变更后需要复核其内容和校验值。

`drive_check` 单独测量默认样车在平面上的直行、横移、斜行、转向和制动轨迹。它将仿真结果与目标指令比较，不能替代实车数据验证。
