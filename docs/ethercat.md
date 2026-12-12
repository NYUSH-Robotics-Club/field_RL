# EtherCAT 工程的离线底盘周期适配

[周期接口](../profiles/control/ethercat/cycle.h)将键盘意图和仿真观测传给纯运动函数，返回车体速度指令。[浏览器示例](../profiles/control/ethercat.cpp)可打包成单个车辆文件。此处没有真实网卡、主从站协议、设备报文或硬件时序。它适合验证运动代码在不同输入、周期和错误条件下的表现，不能据此验证整车总线。

## 验证过的工程版本

已核对 [NYUSH Robotics Club 的 crosstunnel-infantry](https://github.com/NYUSH-Robotics-Club/crosstunnel-infantry/tree/828d42885556acfbd530a345ff9c9a01de331af1) 提交 `828d42885556acfbd530a345ff9c9a01de331af1`。仓库包含 [SOEM](https://github.com/NYUSH-Robotics-Club/crosstunnel-infantry/blob/828d42885556acfbd530a345ff9c9a01de331af1/EcatV2_Master/src/soem/soem/README.md)，但[项目说明第 9–11 行](https://github.com/NYUSH-Robotics-Club/crosstunnel-infantry/blob/828d42885556acfbd530a345ff9c9a01de331af1/README.md#L9-L11)明确区分了新入口和旧 `basic_move`。

- **新入口**　[control/CMakeLists.txt](https://github.com/NYUSH-Robotics-Club/crosstunnel-infantry/blob/828d42885556acfbd530a345ff9c9a01de331af1/control/CMakeLists.txt#L3-L20)将驱动模式测试与综合控制库链接。没有独立运行这一整库。取指定提交的 [input.cpp 第 111–116 行](https://github.com/NYUSH-Robotics-Club/crosstunnel-infantry/blob/828d42885556acfbd530a345ff9c9a01de331af1/control/src/input.cpp#L111-L116)、键值和速度上限，用 [compare_input](../tools/compare_input.py) 单独编译移动表达式。128 组组合全部通过，最大绝对误差约 5.31 × 10⁻⁸。该提交的 `control/src/drive.cpp` 与本地工作区版本不同。
- **旧运动学**　测试首先核验三份策略源码、三个头文件及一份上游测试的 Git blob ID。七份本地文件均与该提交一致。随后在 C 回调中链接该版本的完整全向轮运动学函数，按模拟几何还原车体速度。普通档和加速档各 20 个周期通过。无效反馈未进入算法，几何配置缺失时未放行旧输出。[麦轮诊断](native-motion.md)也只适用于这些历史代码，不能外推到新入口。

## 在浏览器试车

在 `rm-sim` 目录执行。使用带有 Zig 0.13.0 的编译环境，联想上的项目已配置单独的编译器。

```sh
.venv-Linux/bin/python -m tools.build_drive profiles/control/ethercat.cpp \
  --vehicle profiles/import-example.json --output ~/Downloads/ethercat.rmcar.json
```

通过「本席车辆」导入生成的组合包。示例采用[轻型全向底盘](../profiles/import-example.json)的速度与加速度上限。W 的目标为 0.75 m/s，Shift + W 为 1.5 m/s。Q 的目标为 1.2 rad/s，Shift + Q 为 2.4 rad/s。示例使用独立的加速斜坡和超速反馈，未嵌入原仓库的旧运动学源码。车体物理还会受到轮地接触和悬挂影响。

## 替换纯运动函数

在自己的 C 或 C++ 文件包含 `ethercat/cycle.h`，定义 `void my_motion(void *context, const RMCycle *cycle, RMVelocity *out)`。从 `cycle->sample` 读取归一化前进、侧移、转向意图和速度反馈。车体 +X 向前、+Y 向左。速度反馈是非负合速和有符号偏航角速度。输出三个分量的单位依次为 m/s、m/s、rad/s。只有成功时才设置 `out->valid=1`。

复制示例入口，使用自己的回调替换 `mobility`。C 函数在 C++ 入口中使用 `extern "C"` 声明。附加源文件可用 `--unit` 逐个链接，附加头目录使用 `-I`。浏览器模块必须可以独立编译，不需要设备、系统服务或 libc。

- `RMClock` 每台车独立零初始化。调用 `rm_offline_advance` 时传入经过的微秒数、输入样本、回调及上下文。有效输入推进 2 ms 虚拟周期，余数留到下次。40 ms 浏览器步产生 20 次调用，它们共用本次反馈。此机制没有 500 Hz 独立反馈或实时执行保证。
- `RM_OK` 为已更新，`RM_HELD` 为尚未满一个周期，`RM_BRAKE` 立即清零命令。重复或倒序序号、输入无效或观测年龄大于 120 ms、无效数值、经过时间为零或超过 120 ms、无效回调输出，均清空旧命令。下一份符合规则的样本可以重新运行。
- C 测试可设置序号、观测年龄和有效标志。浏览器示例按每次调用自动递增序号并将观测年龄记为 0。浏览器自身会截断输入时间，不能用它独立测量丢帧或链路超期。额外的 Wasm 导出 `ecsim_ticks()` 和 `ecsim_status()` 分别返回虚拟周期累计数及上一状态。

## 复测

在项目 Python 环境运行 `python -m unittest discover -s tests -p test_ecat_offline.py -v`。本机 C11、C++17 和指定历史版本回调共三项通过。缺少相邻源码时历史对照项跳过。另用安装了 Wasmtime 51.0.0 的本机 Python 运行 `python tests/test_ecat_offline.py --wasm /path/to/ethercat.rmcar.json`，验证可信示例包无外部导入，400 个运动周期、两档速度、制动和无效反馈均通过。
