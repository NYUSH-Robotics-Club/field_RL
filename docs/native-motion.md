# 原始底盘代码离线检查

本机已用 Apple Clang 14.0.3 直接编译三份完整的 C 底盘策略及原仓库的主机测试。原有用例通过，ASan 和 UBSan 在本次输入中没有报错。补充用例暴露出一处转速上限契约偏差、一处非有限输入处理问题和一项缓冲区复用风险。当前[原始报告](verification/v04/native-motion.json)的总结果为 `passed=false`。

## 实际覆盖范围

源目录为 `../rm-ecat/EcatV2_Master/src/application/basic_move/native/upstream/`。以下路径均相对此目录。诊断在临时目录编译原文件，未改写仓库，也没有将原项目代码装入浏览器。报告记录了编译参数和逐文件 SHA-256。

| 原始文件 | 本次执行内容 |
|---|---|
| `adapters/chassis/omni_chassis_strategy.c` | 完整四轮全向运动学，独立数值对照和 UL3 训练场运行 |
| `adapters/chassis/mecanum_chassis_strategy.c` | 完整麦轮运动学，原测试与新增边界诊断 |
| `adapters/chassis/swerve_chassis_strategy.c` | 该接口只返回不支持，验证了返回状态。未运行实际舵轮控制算法 |
| `tests/host/test_chassis_strategies.c` | 未修改的原始主机测试。第 29–34 行只验证单轴麦轮输入 |

全向轮用样车轮距、轮径和模拟速比 1。输入的三个分量分别取 −1、−0.5、0、0.5、1，组合三个转速上限，共 375 组。另有 4 次场地调用，一共 379 次有效调用，轮速相对独立计算的最大绝对误差为 0.0000186 rpm，判定门限 0.0001 rpm。专门构造的 3 组无效输入均被拒绝且输出清零。

场地检查把 C 算出的四轮转速按理想全向轮逆变换还原为车体运动指令，再由现有 MuJoCo 样车执行。每次从 UL3 红方 01 出发，运行 1.2 秒，取末 0.2 秒平均车速，再制动 0.8 秒。横移特意缩短，避免撞到旁边的静止样车干扰稳态结果。

| 用例 | 运动指令 | 仿真均值 |
|---|---:|---:|
| 前进 | 0.450 m/s | 0.447 m/s |
| 左移 | 0.225 m/s | 0.224 m/s |
| 旋转 | 0.600 rad/s | 0.598 rad/s |
| 70 rpm 限制下前进 | 0.726 m/s | 0.726 m/s |

这是运动学输出与样车动力学的离线联调。运行中未调用整套工程、设备驱动、固件任务或硬件接口。这里没有验证实车参数、反馈控制周期、执行机构动态和多线程时序。实际定制车型需要对接其源代码的输入、输出、单位、时钟以及依赖，再分别记录覆盖范围。

## 麦轮诊断

1. **上限与接口约定不一致。** `core/chassis/chassis_strategy.h:26,31` 将 `max_drive_speed` 定义为所有轮子共用的绝对转速上限，输出为 rpm。`adapters/chassis/mecanum_chassis_strategy.c:17–27` 在输入 `vx=0.6, vy=0.8, wz=1`、上限 100 rpm 时返回成功和四个值 `[40,20,-60,120]`。平移向量长度为 1，第四个值超出上限 20%。此结论针对该函数输出，未测量实车轮速。
2. **非有限输入仍返回成功。** `adapters/chassis/mecanum_chassis_strategy.c:11–27` 在 `vx=NaN, vy=0, wz=0`、上限 100 rpm 时返回 0，四个输出都不是有限数。该问题通过直接调用函数复现。正常上层输入是否能产生这个值尚未验证。
3. **复用缓冲区时可能保留上次结果。** `adapters/chassis/mecanum_chassis_strategy.c:11–14` 先检查参数再清空结果。测试先用 `[1,0,0,100]` 得到四个 50，再使用同一个输出对象传入 `[0,0,0,-1]`，返回 −1，但轮数仍是 4，旧值仍在。接口没有明确要求错误时清空，此处按调用方风险记录。静态核对 `application/chassis/chassis_controller.c:164–170` 可见该处每次重新初始化结果并检查返回值，不能据此断言这里会使用旧值。该调用文件未参与编译。

## 复测与退出状态

在持有相邻可信代码仓库的开发机上，从 `rm-sim` 目录执行。工具只面向本机可信源码。运行时需要 C11 编译器、项目 Python 环境和对应平台的消毒器运行库。

```sh
.venv-Darwin/bin/python -B -m tools.native_motion_check --output results/native-motion.json
.venv-Darwin/bin/python -B -m unittest discover -s tests -p test_native_motion.py -v
```

第一条诊断遇到以上问题将保存报告并以 1 退出。使用 `--upstream` 可以指定同一仓库结构的其他可信版本。缺少消毒器时可用 `--no-sanitize` 仅运行函数测试。第二条检查诊断工具是否能识别当前代码快照的问题，所以工具测试通过与原始代码存在问题可以同时成立。缺少相邻源码或编译器时，依赖原始代码的工具测试将明确跳过。
