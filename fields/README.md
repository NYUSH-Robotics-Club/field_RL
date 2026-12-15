# 2027 赛场资产与检验记录

UL 使用 RoboMaster 高校赛务发布的 [RMU 2027 场地图纸与可移动道具](https://bbs.robomaster.com/article/1970956)，UC 使用下表所列的第三方场地。规则参考 [RMUC 比赛规则](https://bbs.robomaster.com/wiki/20204847/1969149?source=7)与 [RMUL 比赛规则](https://bbs.robomaster.com/wiki/20204847/1969150) 的 V1.0.0 基线。官方图纸原帖标注 CC BY-NC-SA 4.0。保留来源和限制，图纸、衍生网格及商标的使用应遵守原发布方要求。本目录的配色、网格线及出生点属于本项目的训练配置。官方要求以当季规则和实地为准。

## 运行与坐标

物理入口见 [arena/terrain.py](../arena/terrain.py)，客户端显示见 [web/arena.js](../web/arena.js)。XYZ 为右手坐标，单位为米，**Z 向上**。GLB 为此客户端直接写入 Z-up 数值，外部读取器若默认 Y-up 需要调整显示轴。所有几何保持在场地坐标中的真实位置，无需缩放和二次翻转。资产中保留的 `TrainingPaint_` 训练标记在当前客户端隐藏，也不参与碰撞或测距。每个资产的来源、校验值与三角面数见 [manifest.json](manifest.json)。

| 文件 | 输入 | 坐标转换 | 主要结构 |
|---|---|---|---|
| ul1.glb | RMUL2027_1V1_V1.0.0.stp | (X, −Z, Y) × 0.001 | 5 × 5 m 围挡内场、两片斜隔断、两角地垫 |
| ul3.glb | RMUL2027_3V3_V1.0.0.stp | (X, Z, −Y) × 0.001 | 12 × 8 m 围挡内场、中央地垫、两侧高台、通道与横梁 |
| uc-source.glb | [rmuc2027_mjarena 固定提交](https://github.com/CosmosMount/rmuc2027_mjarena/tree/ffd1eb7d1d1a2d1654125d8f316fdb0fdac6d001/rmuc2027_mjarena/arena_mjcf) | 保留原 XYZ | 3,488,788 个原始三角形，约 28 × 16 m 参考场地，高地、公路、台阶和波纹路 |
| uc.glb | 同一提交的视觉网格，按需减面 | 保留原 XYZ | 752,899 个三角形，硬件加速下的常规显示 |
| uc-lite.glb | uc.glb 的低面数预览 | 保留原 XYZ | 124,403 个三角形，供软件渲染测试，物理不变 |

## UL 地垫与接触

UL 通过 OCCT 读取并三角化官方 STEP 的全部 707 / 1274 个 CAD 面，保留主几何和地面浮雕。MuJoCo 用方盒和凸块组合接触面，以保留斜隔断、倒角和横梁下方的净空。包络内部型腔、外侧支撑和下部截面作了简化。地面摩擦及地垫受压形变尚未按实物校准。

UL 3V3 的场地菜单提供「地垫浮雕接触」。默认平整模式沿用原模型，适合基准测试。开启后按图纸在接触层复原出生区图案下凹 1 mm、中心地垫图案凸起 1 mm、平台地垫图案凸起 0.4 mm。程序从已校验 GLB 中筛选 178 个 STEP 表面三角片，逐一检查相邻区域是否可凸合并，生成 76 个凸块，保留图案中的空洞。画面在两种模式下都显示原图案。UL 1V1 没有这些地垫浮雕。

切换该选项会重建本局、释放席位并清除本席车辆配置，建议先保存录像再切换。原 UL 3V3 中央样车的一只车轮落在图案凹槽上，开启浮雕后两队出发位置从 |Y| = 2.72 m 调至 2.55 m，仍在同一地垫上。直接使用 Python 时可通过 `World("ul3", relief=True)` 选择精细档。图纸所示的浮雕厚度尚未在现场核实。

## UC 显示、测距与碰撞

场地菜单中的「UC 原始显示网格」只切换本机画面，开启后加载约 63 MiB 的 `uc-source.glb`，保留上游 131 个视觉网格的全部三角形。自适应模式通常加载 `uc.glb`，其中高面数网格按 2 mm 或 8 mm 体素聚类减面。软件渲染优先加载 `uc-lite.glb`。这些选项不改变物理接触或雷达测距。

启用 [fast_depth](../arena/fast_depth.py) 的 Embree 静态场地测距时，UC 直接读取通过 SHA-256 校验的 `uc-source.glb`，使用全部 **3,488,788** 个三角形。UL 读取相应 GLB 中的 CAD 三角面，因此即使在平整接触模式下，测距仍保留图纸中的地垫浮雕。另一条 [MuJoCo 测距路径](../arena/lidar.py)单独构建静态场地，UC 使用上游视觉网格，UL 使用默认平整接触模型。两种结果在细节处可能不同。参见[雷达说明](../docs/lidar.md)。

MuJoCo 接触基于第三方接触几何与两张波纹路高度场，剔除 118 组人为封板和两个附加支架。上游在封板时删除的旧碰撞片未重建，开口附近仍需复核。场内活动机构的物理模型保留初始姿态。标准样车及重载样车可在网页按 **B** 查看[能量机关灯光和旋转特写](../docs/uc-rune.md)。原始面数只表示保留上游视觉网格，尚未对照官方 UC STEP 进行完整的几何误差测量。上游仓库授权文本见 [UC-LICENSE.txt](UC-LICENSE.txt)。使用 UC 时从 `.cache` 读取固定 SHA 校验的源资产，若缺失会请求 GitHub 下载。

## 验证

在 MuJoCo 4.1.0 中，对围挡内场采用 10 mm XY 网格，轻微错开两个方向的采样原点，避开台阶边缘。逐点比较导出的 STEP 三角面与接触几何的最高表面。训练网格线等可视标记不进入 CAD 参考数据。详见[采样报告](league-audit.json)。

| 区域 | 样本数 | 绝对差 P99 | 最大绝对差 | 超过 0.01 mm 的点数 |
|---|---:|---:|---:|---:|
| UL 1V1 | 250,000 | <0.001 mm | <0.001 mm | 0 |
| UL 3V3 平整 | 960,000 | 0.4 mm | 1.0 mm | 10,779 |
| UL 3V3 浮雕 | 960,000 | <0.001 mm | <0.001 mm | 0 |

平整档的 10,779 个偏差点中，出生区图案有 3,060 个，中心地垫图案有 5,839 个，平台地垫图案有 1,880 个。两种模式的主结构没有改变。

另以 Embree 直接读取图纸导出的三角面，独立比较墙面和多层通道。18 个采样高度分布在 13 至 406 mm，从可通行剖面沿 X 和 Y 轴双向测距，UL 1V1 共 90,000 条射线、UL 3V3 每档 172,380 条，采样最大差值均小于 0.001 mm。在两处横梁正下方按 5 mm 网格取 22,400 个位置，分别向上和向下测量，所得净高均为 249.5 mm。单元测试还检查两队精细档出生点、制动与跨地垫行驶。

以上差值只反映数字模型与同源 CAD 三角面在指定采样点上的一致性。离散采样不能保证每条缝隙或全部接触方向都一致，也没有消除 CAD 曲面三角化、现场拼装和材料变化的误差。UC 不在本表的检验范围中。UC 测试需要本地缓存，否则会跳过。

在项目根目录使用项目的 Python 环境运行以下命令。

```sh
python -m unittest discover -s tests -p 'test_terrain.py' -v
python tests/audit_terrain.py
```

## 重新生成 GLB

已生成的 GLB 可直接运行。只有从 CAD 重建资产才需要独立的构建环境，以下示例在项目目录执行。

```sh
# 先用项目环境缓存并校验第三方参考几何。
python -c "from tools.scene import reference; reference()"
# 另建导出环境，避免影响物理运行依赖。
uv venv --python 3.12 .venv-cad
uv pip install --python .venv-cad/bin/python cadquery-ocp-novtk==8.0.1.1.0 numpy==2.5.5
.venv-cad/bin/python tools/build_fields.py
# 原始 UC 网格需单独生成，供原始显示和 Embree 静态场地测距使用。
.venv-cad/bin/python tools/build_fields.py --only uc-source
```

转换器首次运行通过 curl 将两套官方 STEP 下载到 `.cache`，支持 `--cache` 指定包含 `ul1.stp`、`ul3.stp` 的其他目录。默认依次生成 UL 3V3、UL 1V1、UC 常规和 UC 轻量网格，也可用 `--only ul1`、`--only ul3` 或 `--only uc` 单独构建。UC 固定从项目 `.cache` 读取。上游网格变更时需同时重建 `--only uc-source`，并在 `--only uc` 后运行 `--only uc-lite` 刷新显示预览。预览按 12–36 mm 体素进一步聚类，细部可能简化或错位，尺寸核验不使用该文件。新赛季更新需同时调整输入哈希、装配方向、物理凸块、出生点和检验点。


## UC 静态地面校正

已在[官方 STEP 的六个子件](../docs/verification/v04/uc-vertices.md)上核对 4,692 条顶点记录。上游碰撞片的厚度在中面两侧各占 2.5 mm，导致大地面和中央高地的斜面接触标高偏高。0.4 按斜面方程、朝向和厚度筛选 429 片大地面与 137 片中央高地碰撞片，沿竖直方向下移约 2.501 mm，保留原来的水平边界。出生面高度相应修正。仅在这两类平面生效。[14 点复测](../docs/verification/v04/uc-check.md)约束数字模型的标高，未验证全部接缝和轮地接触。

## 署名与许可

RMUL 1V1 和 3V3 场地取自 RoboMaster 高校赛务发布的 [RMU 2027 场地图纸与可移动道具](https://bbs.robomaster.com/article/1970956)。本项目做了单位及轴向变换、三角化、显示配色和训练标记。UL 衍生网格按原图纸相同的 [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/deed.zh-hans) 许可非商业共享。UC 参考场地保留[上游许可](UC-LICENSE.txt)。
