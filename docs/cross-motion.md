# 过洞步兵四全向轮离线控制

[new_controller()](../arena/cross_native.py) 在每个仿真步读取四个虚拟轮轴角速度，给出同一组轮轴的速度目标和输出扭矩。Mac arm64 和 Ubuntu 22.04 x86-64 可直接运行固定版本的 C++ 行走表达式。每台车独立保存上一时刻的目标速度和输入输出数组。

## 版本和边界

依据 NYUSH Robotics Club 的 [crosstunnel-infantry 提交 828d428](https://github.com/NYUSH-Robotics-Club/crosstunnel-infantry/tree/828d42885556acfbd530a345ff9c9a01de331af1) 中的 `control` 入口。参考 [键盘平移归一化](https://github.com/NYUSH-Robotics-Club/crosstunnel-infantry/blob/828d42885556acfbd530a345ff9c9a01de331af1/control/src/input.cpp#L111-L116)、[行走参数](https://github.com/NYUSH-Robotics-Club/crosstunnel-infantry/blob/828d42885556acfbd530a345ff9c9a01de331af1/control/include/infantry/config.hpp#L125-L132) 和 [四轮解算与反馈](https://github.com/NYUSH-Robotics-Club/crosstunnel-infantry/blob/828d42885556acfbd530a345ff9c9a01de331af1/control/src/modules.cpp#L54-L87)。历史 `basic_move` 与本地不同版本的 `rm-ecat` 没有参与这次对照。此处仅核实了四个行走输出，未在该段找到独立升降输出。

默认几何沿用该版本的轮半径 0.07 m、半轮距 0.27 m 和半轴距 0.27 m。原生模式保持源码常量。单独使用 Python 版 [CrossMotion](../arena/cross_motion.py) 可按 CAD 轮心位置覆盖几何参数。覆盖后几何与上游默认配置有差异，需重新验证实际场景中的车速、转弯和接触。软件以 2 ms 为参考周期，平移和转向上限分别为 0.9 m/s 和 1.2 rad/s。每个平移分量的加速度上限为 3 m/s²，角加速度上限为 6 rad/s²。模型按 [DJI M3508 P19 手册第 13 页](https://rm-static.djicdn.com/tem/17348/RoboMaster%20M3508%E7%9B%B4%E6%B5%81%E6%97%A0%E5%88%B7%E5%87%8F%E9%80%9F%E7%94%B5%E6%9C%BA%E4%BD%BF%E7%94%A8%E8%AF%B4%E6%98%8EV1.0%EF%BC%88%E4%B8%AD%E8%8B%B1%E6%97%A5%EF%BC%89.pdf#page=13) 的输出轴系数 0.30 N·m/A 作线性换算。软件共同限幅折算为 4.3944 N·m，不能视作连续额定扭矩。

## 仿真接口

每辆车各建一个实例。车体前向、左向、逆时针旋转为正。轮轴顺序固定为右前 RF、左前 LF、左后 LR、右后 RR，各自向前滚动的分量为正。根据源码矩阵的三个分量推算，仿真轮位依次对应源码数组下标 1、2、3、0，解算值换到正向滚动约定时的符号为 −、+、−、+。这项约定仅用于虚拟模型。

```python
from arena.cross_native import new_controller

controller = new_controller()
print(controller.native)  # True 代表本车使用本机原生库
output = controller.step(
    dt=0.002, forward=1, left=0, ccw=0, boost=False,
    brake=False, wheel_rates=(0.0, 0.0, 0.0, 0.0),
)
```

- `step` 接收取值在 [−1, 1] 的三个输入，键盘对应 W−S、A−D 和 Q−E。默认半速，Shift 全速。原代码的 Ctrl 低速档当前没有桌面输入。已有物理单位速度目标时用 `step_velocity(dt, forward, left, ccw, brake, wheel_rates)`，单位依次为秒、m/s、m/s、rad/s，轮速用 rad/s。
- `output.targets` 和 `output.torques` 分别为四轮目标转速 rad/s 和输出轴扭矩 N·m。`velocity` 是经加速度约束的车体目标值，实际车速取自 MuJoCo。`limited` 表明四轮扭矩已按统一比例缩小。
- 刹车会清零目标并按当前转速施加阻尼。无效时间步、非有限输入或反馈长度错误会使 `valid=False` 并清零输出。回放重置和车辆重生时调用 `reset()`。

## 本地原生库

[离线构建工具](../tools/build_cross_native.py) 复用[源码对照工具](../tools/cross_motion_oracle.py)的四个 SHA-256 校验和行走片段。键盘输入使用原 C++ 的按键归一化，模拟量输入使用兼容的比例换算，物理单位输入通过 `step_velocity` 送入速度限制。三条路径共用原 C++ 加速度限制、四轮分解、速度误差反馈和共同限幅。刹车与仿真轮轴的方向换算由适配层处理。

运行时只从本项目的私有 `local-models/` 加载对应平台的固定文件。加载前校验架构和库的 SHA-256，随后查找唯一导出的 `cross_drive_v1` 函数。平台不支持、库缺失、哈希不符或加载失败时，本车自动回退到 Python，`controller.native` 为 `False`。仿真服务不执行编译器、上游构建脚本、硬件总线或固件。两份本地动态库不随通用包发布。

开发者在 Mac 上用 Apple Clang 14 和 Zig 0.13.0 分别构建两份库。重编译会替换本地原生文件。若工具链变化造成哈希不同，先核对编译环境和产物，再更新加载器中的固定哈希。已经运行的仿真进程需要重启才能换库。

```sh
python -m tools.build_cross_native --control-dir /path/to/crosstunnel-infantry/control
python -m tools.build_cross_native --control-dir /path/to/crosstunnel-infantry/control --zig-linux /path/to/zig
python -m unittest discover -s tests -p test_cross_native.py -v
```

在两台主机的本地库上分别运行 [5 项测试](../tests/test_cross_native.py)。每台均通过 128 组键盘组合、21,760 个仿真步对照。另覆盖连续输入、物理单位输入、刹车、异常反馈、独立座位状态和回退路径。私有库缺失时，原生全量对照标记为跳过。

## 复核

在 `rm-sim` 目录运行。单元测试需要 MuJoCo 和 NumPy。第二条命令另需 C++17 编译器和指定版本的只读源码目录。工具先校验四个文件的 SHA-256，再在临时目录编译行走片段。

```sh
python -m unittest discover -s tests -p test_cross_motion.py -v
python -m tools.cross_motion_oracle --control-dir /path/to/crosstunnel-infantry/control --output /tmp/cross-motion.json
```

本次按上游默认几何、模块启用、功率比例 1、无刹车进行对照。遍历 128 组键盘组合，每组 170 步，含静止和独立变化的合成轮速。21,760 步中有 19,655 步触发共同限幅，超容差步数为 0。

| 比对量 | 最大绝对误差 | 允许误差 |
| --- | ---: | ---: |
| 四轮目标转速，rad/s | 1.32 × 10⁻⁵ | 1 × 10⁻⁴ |
| 四轮输出扭矩，N·m | 9.86 × 10⁻⁶ | 1 × 10⁻⁴ |
| 车体速度目标各分量，m/s 或 rad/s | 8.86 × 10⁻⁷ | 1 × 10⁻⁵ |

另有[单元测试](../tests/test_cross_motion.py)用通用四轮 MuJoCo 台架实测前行、左移和原地转向，只向轮关节施加力矩。两类检查均未运行整车固件，未验证电源、热衰减、通信时序、轮胎滑移标定或特定 STEP 装配的实车误差。
