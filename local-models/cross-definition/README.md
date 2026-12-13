# 过洞步兵 · CrossTunnel-Gen1 模型定义

本目录是 **CrossTunnel-Gen1 机器人的权威模型定义**（authoritative model definition）。它自带 MuJoCo MJCF、物理参数、机器人元数据、显示网格和预览资源，可以独立于训练室加载和校验。

需要说明的是：运行时的仿真场景**仍由** [`arena/cross.py`](../../arena/cross.py) 与 [`local-models/cross-model.json`](../cross-model.json) 组装，本目录尚未被运行时直接读取。当前两者是并列关系：本目录给出模型定义本身，训练室沿用原有的装配路径。

## 来源

| 项目 | 值 |
|---|---|
| 上游仓库 | [NYUSH-Robotics-Club/crosstunnel-infantry](https://github.com/NYUSH-Robotics-Club/crosstunnel-infantry) |
| 本地源包 | `/Users/jin/Documents/ChatGPT/Infantry/CrossTunnel-Gen1` |
| 房间修订 | `444bdc23323872004b475904f5d8acec5d13387d` |
| 部署脚本 | [`tools/deploy_cross_definition.py`](../../tools/deploy_cross_definition.py) |

房间修订 `444bdc23323872004b475904f5d8acec5d13387d` 对应训练室仓库的**第一代版本提交**（`第一代版本 · RM Sim 2027 过洞步兵桌面训练系统`），也就是 [`robot.json`](robot.json) 中 `room_revision` 字段记录的基线。模型定义由该房间修订派生，因此本目录的物理与训练室现有行为保持一致。

上游仓库提供的是四轮行走控制表达式（键盘输入与四轮解算），与本目录的模型定义分工不同：控制部分见[行走代码说明](../../docs/cross-motion.md)，模型定义以本目录为准。

## 生成链

三个文件由源包的 `export_model.py` 一次性生成，共享同一棵 MJCF 树：

`model.xml` → `physics.xml` → `robot.json`

| 步骤 | 产物 | 内容 |
|---|---|---|
| 1 | `model.xml` | 完整模型。由 `arena/cross.py` 的 `build()` 生成底盘、悬挂与四轮执行器，挂上轮速与轮端力矩传感器，再由 `add_visual()` 从 `cross.glb` 取出三角网格写成 `meshes/*.msh`，作为 `group="2"` 的纯显示几何挂入。显示几何的 `contype`/`conaffinity` 均为 0，不参与碰撞也不计入质量。 |
| 2 | `physics.xml` | 第 1 步的物理部分，不含显示层。`export_model.py` 先写出这一份纯物理版本，因此它可以脱离网格单独加载。 |
| 3 | `robot.json` | 从同一棵树的模型中读出执行器、关节、传感器与质量，写成机器人的元数据汇总。`gimbal` 为 `null`，`gimbal_motors` 为空数组。 |

换句话说，`model.xml` 是 `physics.xml` 加上显示网格后的超集，`robot.json` 则是从同一模型派生的参数索引。三者必须同步更新，不能单独替换其中一份。

## 文件

| 路径 | 说明 |
|---|---|
| `model.xml` | 带显示网格的 MJCF，加载后为 `nq=27`、`nu=4` |
| `physics.xml` | 纯物理 MJCF，不依赖网格，加载后同为 `nq=27`、`nu=4` |
| `robot.json` | 机器人元数据：质量、执行器、传感器、控制参数 |
| `meshes/` | **50 个** 显示网格（`.msh`），与 `model.xml` 中的 `<mesh>` 声明一一对应 |
| `visual/` | 预览资源：`preview.glb`、`mujoco.png`、`in-room.png` |
| `SHA256SUMS` | 上述复制文件的 SHA-256 清单 |

网格总数为 50，与 `model.xml` 中声明的 50 个 `<mesh>` 元素一致，没有多余或缺失的文件。

## 校验

在本目录内执行：

```sh
cd local-models/cross-definition
shasum -a 256 -c SHA256SUMS
```

清单只覆盖从源包复制而来的文件。全部条目显示 `OK` 且退出码为 0，说明目录内容与源包一致。

刷新目录时使用仓库内的部署脚本：

```sh
python tools/deploy_cross_definition.py
```

脚本只依赖 Python 3 标准库，默认从上述本地源包复制到 `local-models/cross-definition`，可重复执行。源包不存在时会直接报错并停止。

## 边界

- 网格只用于显示。上装外观从原始 `车架.STEP` 的静态装配位置转换而来，没有附加质量、动力关节或碰撞体。
- 9.672 kg 是底盘估重，未覆盖完整上装，也不是实车称量值。质量依据见[质量依据](../../docs/mass-sources.md)。
- 本目录不包含云台定义，也没有瞄准、发射或判伤逻辑。
