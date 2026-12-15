# 过洞步兵（CrossTunnel）伸头/缩头越界根因分析与实车固件改动建议

> 对照基准：上游仓库 [`NYUSH-Robotics-Club/crosstunnel-infantry`](https://github.com/NYUSH-Robotics-Club/crosstunnel-infantry) 提交 `828d428` 与仿真仓库 `field_RL`。
> 约束前提：**保持 `crosstunnel-infantry` 现有控制分层（`InputRouter → PosturePlanner → AxisController`）、单共享五次多项式同步轨迹与三姿态包络整体结构不变**，仅提出最小化、可实测验证的边界保护与逻辑一致性改进。

---

## 一、在 MuJoCo 仿真中复现的 4 类越界 / 误报根因

在 `field_RL` 的 `ul3 / cross` 仿真环境中运行 15 组覆盖原地、行进转向、颠簸、高频 Z/X 切换与随机对抗输入的压力测试后，稳定复现了 3 类直接导致状态机锁死（`Fault::Alignment` / `Fault::Travel`）的问题及 1 类过渡边缘隐患：

| # | 现象与复现场景 | 仿真表现 | 根因定位 | 实车固件是否存在同等风险 |
|---|---|---|---|---|
| 1 | 行进转向中缩头到位瞬间锁死（场景 2：`retract_while_driving_turret`） | `RETRACTING → RETRACTED` 下一拍立刻 `Fault::Alignment`（`small` 误差仅 `+0.0198 rad`，约 52 码） | `folded_arrival()` 允许非对称到达窗口 `small ∈ [-40, +100]` 码、`big ∈ [-90, +155]` 码；但 `RETRACTED` 维持检查在 legacy 分支仅允许 `±tolerance`（`±50` 码），导致合法到位值立刻被判越界 | **条件存在**：`control/src/posture.cpp:270-272` 在 `pitch_recovery[0].enabled == false` 时存在完全相同的窗口不对称；开启 `pitch_recovery` 后依赖 `calibrated_pose(1)` 才规避 |
| 2 | 移动中连续伸头/缩头触发相位锁死（场景 8：`cycles_moving`） | `EXTENDING` 阶段 `phase=0.143`、`\|small_phase - big_phase\|` 刚越过 `0.025` 即爆 `Fault::Alignment` | `posture.cpp:282`（致命故障判定）与 `posture.cpp:484`（`together` 暂停等待判定）**共用了同一个阈值 `p.path_phase_error = 0.025`**，导致“慢轴暂停等追赶”在非 trial 模式下成为死代码——刚超 2.5% 就直接 `fail()` 返回 | **明确存在（高优先级）**：`control/src/posture.cpp:281-282` 与 `484-489` 逻辑完全一致，实车关闭 `control_trial` 进入正式比赛模式后会立刻暴露 |
| 3 | 颠簸/急停后伸头到位触发行程越界（场景 11：`retract_over_bump_ul3`） | 伸头到位瞬间 `big` 惯性回弹 `-0.0204` 电机 rad（仅 `0.68°` 关节角），触发 `Fault::Travel` | 未移植 `pitch_limit_calibration.hpp` 的 `envelope[0..2]` 标定包络；`±50` 码窗口过窄，且 `big` 轴 `velocity_ki = 0`、重力前馈未标定（`gravity_calibrated = false`），无法抑制冲击回弹 | **部分存在**：实车 `pitch_limit_calibration.hpp:35-38` 已配置较宽的 `envelope[0..2]`（`big` `[11925, 13490]`），但 `big` 轴 `velocity_ki = 0` + 无重力前馈在实车颠簸下同样存在静态垂坠与回弹超调 |
| 4 | `ALIGN_YAW` 阶段 `small` 目标未随 `big` 波动重钳位 | 伸头转回 `yaw` 对齐期间若 `big` 受底盘加减速晃动，`small` 目标停留在旧值，可能逼近 `small_upper_at(big)` 边界 | `posture.cpp:415-434` 在 `AlignYaw` 只更新 `targets_.position[0]`，未在非折叠态持续对 `targets_.position[1]` 执行 `small_buffered_bounds` 钳位与 `targets_.position[2] = p.big_extended` 锁定 | **明确存在**：`control/src/posture.cpp:415-434` 未对 `small`/`big` 目标做边界重钳位 |

---

## 二、仿真环境已落地的修复（`filed_RL`）

在不改变 `crosstunnel-infantry` 三轴级联结构与状态机迁移图的前提下，在 `arena/cross_gimbal.py` 完成了 4 处最小修复：

1. **移植标定三姿态包络（与 `pitch_limit_calibration.hpp` 对齐）**：将 `envelope[0/1/2]` 完整映射到 `Posture.small_envelope` / `big_envelope`，统一用于 `extended_pose`、`folded_pose()` 和 `travel` 判定，消除 `folded_arrival()` 与 `RETRACTED` 窗口矛盾。
2. **分离相位暂停阈值与相位故障阈值**：保留 `path_phase_error = 0.025` 作为共享轨迹 `phase` 暂停等待阈值，新增独立 `path_phase_fault = 0.065`（约 6.5% 行程）作为致命 `Fault::Alignment` 阈值，使“慢轴暂停等待”真正生效，同时卡死/严重脱步仍会可靠触发故障锁死。
3. **补齐 `ALIGN_YAW` / `ALIGN_PITCH` 目标边界保持**：伸头态进入 `ALIGN_YAW` 时持续按 `small_buffered_bounds(big)` 钳位 `small` 目标并锁定 `big = big_extended`；折叠态 `ALIGN_YAW` 锁定 `small/big` 在缩头端点；修正 `yaw_excursion` 时间补偿为四舍五入毫秒。
4. **验证结果**：15 组压力测试（含 6,000 步随机移动/急刹/颠簸/Z-X 频繁切换）全部 **0 故障、0 越界**，并已固化为回归测试 `tests/test_cross_posture_stress.py`。

---

## 三、对实车仓库 `crosstunnel-infantry` 的具体代码改动建议

所有建议均保持原模块结构与接口不变，按优先级排序：

### 建议 1（必改）：拆分 `path_phase_error`（暂停）与 `path_phase_fault`（故障）
- **涉及文件**：
  - `control/include/infantry/config.hpp`（`PostureConfig`）
  - `control/src/posture.cpp`（第 273-283 行 & 第 480-489 行）
- **问题**：当前 `posture.cpp:282` 与 `484` 均比较 `p.path_phase_error`（`0.025`）。当实车进入正式赛场模式（`control_trial(c) == false`）时，底盘急刹、过坎或重力差只要让两轴瞬时相位差达到 2.6%，就会跳过 `484` 行的暂停等待直接 `Fault::Alignment` 停机。
- **建议改动**：
  - 在 `PostureConfig` 增加 `float path_phase_fault = 0.065f;`（需通过实车空载/带载慢速伸缩实测走廊净空后微调，保证 `path_phase_fault > path_phase_error`）。
  - `posture.cpp:282` 改为：
    ```cpp
    if (!control_trial(c))
        aligned = aligned && std::abs(small_phase - big_phase) <= std::max(p.path_phase_fault, p.path_phase_error);
    ```
  - `posture.cpp:484` 保持 `p.path_phase_error` 不变，用于温和暂停 `phase_` 等待慢轴跟上。

### 建议 2（高优）：统一 legacy 模式下的 `RETRACTED` 判定与 `folded_arrival()`
- **涉及文件**：`control/src/posture.cpp`（第 204-206 行、第 269-272 行）
- **建议改动**：即使未来在某台测试车上临时关闭 `pitch_recovery[0].enabled`，`Retracted` 状态的维持判定也应复用 `folded_arrival()`（而非退回到窄于 `retracted_max_offset` 的 `±p.tolerance`），避免到位即报错：
  ```cpp
  if (effective == PostureState::Retracted)
      aligned = aligned && (c.pitch_recovery[0].enabled ? calibrated_pose(1) : folded_arrival());
  ```

### 建议 3（高优）：在 `AlignYaw` 阶段持续钳位 `small` 目标与锁定 `big` 目标
- **涉及文件**：`control/src/posture.cpp`（第 415-434 行）
- **建议改动**：在 `PostureState::AlignYaw` 分支中，当 `!folded_yaw_alignment_`（伸头态回正 yaw 准备缩头）时，持续按当前 `big.position` 对 `targets_.position[1]` 执行 `small_buffered_bounds` 钳位并保持 `targets_.position[2] = p.big_extended`；当 `folded_yaw_alignment_` 时保持缩头目标，防止底盘冲击时小 pitch 靠近上边界触发 `limit_recovery` 反复打断对齐。

### 建议 4（中优）：完成 `small` / `big` 重力前馈标定与实测 `big` 轴小积分项
- **涉及文件**：`control/board/robot_config.hpp`、`control/board/small_pitch_gravity.hpp`、`control/board/legacy_gimbal.hpp`
- **建议改动**：
  - 目前 `gravity_calibrated = false` 且 `big` 轴 `velocity_ki = 0`。伸头/缩头全程中大、小 pitch 的重力力矩随角度非线性变化，无前馈时纯靠 P 位置环产生稳态静差（正是缩头后静差达 52 码并逼近边界的物理根源）。
  - 建议按 `tools/infantry/fit_gravity.py` 流程在实车上完成 `small` 与 `big` 耦合重力拟合，打开 `gravity_calibrated`，并给 `big` 轴引入小幅带抗饱和的 `velocity_ki`（仅在实车台架验证无振荡后启用），可将伸缩同步误差与端点静差压低一个数量级。

### 建议 5（高优）：`yaw_excursion_during_pitch` 暂停期间保持当前轨迹目标而非每拍覆写为实测值
- **涉及文件**：`control/src/posture.cpp`（第 342-351 行）
- **问题**：当前 `yaw_excursion_during_pitch` 分支每拍执行 `targets_.position = {locked_yaw_, small.position, big.position}`。由于每拍都把 `small`/`big` 目标重置为当前实测位置，位置误差恒为 `0`；在重力前馈未标定（`gravity_calibrated = false`）时，位置环失去抗重力保持力矩，`small` 轴会在暂停期间受重力持续下坠，迅速拉大与 `big` 轴的相位差并触发 `Fault::Alignment`（已在 6,000 步随机对抗压测中复现）。同时 `entered_ += uint32_t(dt * 1000.f)` 在控制频率高于 1 kHz 时会截断为 `0`。
- **建议改动**：暂停时保持进入暂停前的 `targets_.position[1]` 与 `targets_.position[2]` 不变，仅把 `targets_.position[0]` 设为 `locked_yaw_`；时间补偿改用四舍五入毫秒或浮点余数累加：
  ```cpp
  targets_.position[0] = locked_yaw_;
  targets_.velocity = {};
  ```

### 建议 6（补充）：在同步暂停机制中引入“提前暂停带 + 持续脱步超时”
- **涉及文件**：`control/src/posture.cpp`（第 484-489 行）
- **建议改动**：将 `together` 的提前暂停带设为 `0.5 × path_phase_error`（例如 `0.0125`），在尚未触及 `0.025` 硬边界前先温和暂停 `phase_` 等待慢轴跟上；若累计脱步超过 `350 ms` 仍未追平，再主动触发 `Fault::Alignment`。这样既保留 `0.025` 硬安全走廊不变，又能可靠拦截电机退化/卡滞故障。

### 建议 7（视觉打符相关）：核实实车小 pitch 仰角上限以覆盖 RMUC 大能量机关
- **涉及文件**：`control/board/pitch_limit_calibration.hpp`（`small_manual_max` / `small_upper_anchor_value`）
- **实测发现**：当前标定 `small_manual_max = 8506`（相对伸头水平位 `8250` 仅 `+256` 码 ≈ `+5.6°` 仰角）。在 RMUC 场地距大能量机关（中心高 `2.599 m`，扇叶范围 `1.90–3.30 m`）约 `7–9 m` 处，叠加弹道重力下坠补偿后需要 `+12° ~ +30°` 仰角。仿真中已在视觉打符模式下开放 `small_vision_max`（`+0.68 rad`），实车上车测试大能量机关视觉闭环前请同步核实机械仰角行程与编码器上限标定。
