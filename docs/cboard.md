# C 板底盘运动代码的离线接入

当前有两条入口。两种程序都只在仿真中生成车体速度指令，编译后通过电脑端的车辆包导入。

| 入口 | 实际使用的代码 | 已验证范围 |
|---|---|---|
| [cboard.cpp](../profiles/control/cboard.cpp) | [独立 C11 演示回调](../profiles/control/cboard/cb_demo.h) | 归一化输入、两档速度、虚拟时钟、速度反馈、制动和失效处理 |
| [cboard_nyush.cpp](../profiles/control/cboard_nyush.cpp) | 用户指定的 [NYUSH-Robotics-Club/rm-cboard-control](https://github.com/NYUSH-Robotics-Club/rm-cboard-control/tree/9abf344f127f7355b65532b9a0aa75e983292ea8) 中的 [omni_chassis_strategy.c](https://github.com/NYUSH-Robotics-Club/rm-cboard-control/blob/9abf344f127f7355b65532b9a0aa75e983292ea8/adapters/chassis/omni_chassis_strategy.c) 原始 C 文件 | 原始全向底盘运动学计算、输出联合限幅、四轮结果回算仿真车体速度 |

上游核对版本为 `9abf344f127f7355b65532b9a0aa75e983292ea8`。原始源文件和对应的专用编译产物均留在本机，不放入通用发行包。整个过程不启动 MCU、实时操作系统、硬件驱动或外设。此方式不能直接运行整套固件，也不能证明实车的动力学响应。

## 从原始 C 文件生成本地车辆包

在 `rm-sim` 目录执行以下命令。Python 环境需能运行本项目，并安装 `ziglang==0.13.0`，或用 `RM_ZIG_PYTHON` 指定装有 Zig 的 Python 可执行文件。Mac 的现有仓库位于示例的相对路径。其他电脑应替换为可信的本地仓库路径。

```sh
C=../research/rm-cboard-control
python -m tools.build_drive profiles/control/cboard_nyush.cpp \
  --unit "$C/adapters/chassis/omni_chassis_strategy.c" \
  -I profiles/control/cboard/freestanding \
  -I "$C/core/chassis" -I "$C/core/common" -I "$C/config" \
  --vehicle profiles/import-example.json --output nyush-omni.rmcar.json
```

`--unit` 将上游源文件按 C11 单独编译并与 C++17 入口链接。专用头目录只为该 WebAssembly 编译提供所需的数学运算和内存清零函数，不依赖宿主库。原始 C 源文件无需改动。

[适配头](../profiles/control/cboard/nyush_omni.h) 调用上游 [ChassisStrategy 接口](https://github.com/NYUSH-Robotics-Club/rm-cboard-control/blob/9abf344f127f7355b65532b9a0aa75e983292ea8/core/chassis/chassis_strategy.h)。采用本项目样车的四轮对称几何和虚拟轮组参数，额定合速度上限 1.5 m/s、角速度上限 2.4 rad/s，与 [import-example.json](../profiles/import-example.json) 配套。WASD 控制前后和横移，QE 控制转向，Shift 从半速切换至全速，空格制动。斜向平移先归一化。平移和转动叠加时，上游策略可对四轮结果一起缩放，适配头再从实际返回的四轮值回算车体速度。MuJoCo 的样车驱动继续执行加速度和接触求解。这里没有读取实车轮组配置。换车后需同步核对 JSON、运动上限与仿真轮组几何。

## 自己实现纯运动回调

没有上游工程时，可以单独编译自带的示例。

```sh
python -m tools.build_drive profiles/control/cboard.cpp \
  --vehicle profiles/import-example.json --output cboard-demo.rmcar.json
```

[sim_drive.h](../profiles/control/cboard/sim_drive.h) 提供纯 C 回调。复制演示入口，在自己的适配层把纯运动函数接入 `SimDrive.update`。若需要单独编译 C 文件，在头里声明 C 链接入口并通过 `--unit` 传入，保留 C 文件的原始编译语义。每个浏览器程序拥有独立的状态，`SimReset` 应可重复调用。

- `SimClock` 记录回调输入累计的微秒数、步号和当前时间步。它来自模块输入间隔，不等同于物理求解器的 2 ms 固定步，也不代表固件硬件时钟。
- `SimCommand` 的三个轴均在 −1 至 1 之间，分别为向前、向左和逆时针。平移按合向量限幅。`boost` 和 `brake` 各为 0 或 1。
- `SimFeedback` 为水平速率大小、绕机体 Z 轴角速度及反馈年龄。当前浏览器 ABI 未单独提供反馈年龄，示例填 0。上游纯运动学接口只接受指令与几何数据。独立 C 示例使用速度反馈并在 0.2 秒内渐启。
- `SimMotion` 的平移分量单位为 m/s，转动分量单位为 rad/s。回调写全三个值后返回 1。空输入、制动、无效数值、输出缺失或越界、回调拒绝、输入间隔或反馈年龄达到 250 ms 时，C 接口输出归零并调用状态复位。浏览器没有新输入时还依赖独立的 Worker 和服务端超时处理。

## 验证

[离线测试](../tests/test_cboard_offline.py) 会先核对本地原始 C 文件和三个依赖头的 SHA-256，再编译直接使用该回调的 C11 主机测试。缺少可用 C 编译器或原仓库时跳过相应项。后两个命令另需安装 `wasmtime` 的 Python，使用刚生成的两个私有车辆包。

```sh
python -m unittest discover -s tests -p test_cboard_offline.py -v
python tests/test_cboard_offline.py --wasm cboard-demo.rmcar.json
python tests/test_cboard_offline.py --nyush-wasm nyush-omni.rmcar.json
```

本机 C11 测试两项通过。两个 WebAssembly 模块均为零宿主导入，ABI v1。NYUSH 入口按 WASD、QE、Shift 的 128 种组合检查，其中 24 种触发联合缩放，与仿真几何独立解的最大分量绝对差约 1.67 × 10⁻⁷。另行编译运行了原仓库的[底盘策略主机测试](https://github.com/NYUSH-Robotics-Club/rm-cboard-control/blob/9abf344f127f7355b65532b9a0aa75e983292ea8/tests/host/test_chassis_strategies.c)，通过。以上数值描述运动指令的一致性，不包含实车位姿误差。
