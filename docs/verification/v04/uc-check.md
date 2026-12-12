# UC 裸赛场的静态标高抽检

本记录针对**未经标高校正的上游碰撞几何**。在大地面和中央高地的 14 个内部点，MuJoCo 视觉网格与官方 STEP 标高的最大绝对差小于 0.001 mm，碰撞面则高出约 **2.501 mm**。命中的 11 个碰撞体沿法线向两侧各加厚 2.5 mm，足以解释这些点的偏差。[逐点数据](uc-points.json)保留了测量坐标、官方面号、标高及命中的几何名称。

## 来源与坐标

- RoboMaster 高校赛务[原帖](https://bbs.robomaster.com/article/1970956)中的 [RMUC2027_V1.0.0.stp](https://hz-rm-bbs-web-prod.oss-cn-hangzhou.aliyuncs.com/080ae7230f6c469c9bec9d2c892797b61791994813953/RMUC2027_V1.0.0.stp)，653,443,279 字节。实测 MD5 为 `3d3d6a411f44e9a4983794261b3f0bf7`。SHA-256 见逐点数据。官方 STEP 不随本项目分发。
- [第三方场地固定版本](https://github.com/CosmosMount/rmuc2027_mjarena/tree/ffd1eb7d1d1a2d1654125d8f316fdb0fdac6d001/rmuc2027_mjarena/arena_mjcf)及本地[网格清单](../../../fields/manifest.json)。[物理入口](../../../arena/terrain.py)按项目约定去除上游附加封板和支架。本次读数未对碰撞面作标高校正。

仅解析官方 STEP 中两组地面实体。大地面实体为 `#23736`，装配变换 `#24858` 为恒等。中央高地地面实体为 `#1781935`，按 `#1782093` 和 `#2624881` 逐级装配，净 Z 平移 −2.877643492631 mm。小于 0.000001 mm 的横向变换和旋转所致位移可忽略。坐标轴保持 XYZ，毫米制下以大地面底板外框的 XY 中点为水平原点，底面标高对齐到 −301 mm。两组装配坐标统一减去 `(0.007206605, 1624.3436765, -1640.34367649)` mm。未按局部面分别拟合变换或缩放。此方法检验相对尺寸和标高，不能验证现场绝对坐标原点。

## 边界与尺寸

沿 `ADVANCED_FACE → FACE_OUTER_BOUND / FACE_BOUND → EDGE_LOOP → ORIENTED_EDGE → EDGE_CURVE → VERTEX_POINT` 读取边界端点，检查每条环首尾闭合。用这些点拟合坡度并计算范围。表中尺寸和标高均为毫米，所列标高只描述相应平面。

| 项目 | STEP 参考 | uc-source.glb 对应顶点 |
|---|---:|---:|
| 底板外框长 × 宽，面 `#21572` | 27,999.9915 × 16,003.1311 | 27,999.9924 × 16,003.1319 |
| 大地面双坡中线 Z，面 `#14671`、`#18400` | −1.000 | −1.000 |
| 大地面两侧外缘 Z | −210.5284 | −210.5284 |
| 中央高地双坡中线 Z，面 `#1762401`、`#1763813` | 299.000 | 299.000 |
| 高地与大地面同一 Y 的平面高差 | 300.000 | 300.000 |
| 两组平面对 Y 轴的坡角绝对值 | 1.500° | 1.500° |

五个面按表中顺序各有 14、219、217、116、114 个端点。跨面去重得到 652 个独立坐标。对每个坐标在各版本 GLB 的全部位置顶点中求三维欧氏最近距离。原始网格的 652 个最近顶点互不重复。

| 显示文件 | 三角形数 | 最近顶点距离 ≤ 0.01 mm | 最近顶点距离最大值 |
|---|---:|---:|---:|
| uc-source.glb | 3,488,788 | 652 / 652 | 0.00057 mm |
| uc.glb | 752,899 | 562 / 652 | 1.00106 mm |
| uc-lite.glb | 124,403 | 513 / 652 | 6.01037 mm |

减面会合并顶点。上述距离只描述参考端点到显示顶点的单向距离。合并顶点后原位置仍可能落在三角形内部，因此不能将此值解释为表面最大偏差或碰撞误差。

## 独立核验内部点

取 X 为 −6、−2、2、6 m，Y 为 −2、−1、1、2 m 的 16 个组合。以 |X| = 6 m 检查大地面，|X| = 2 m 检查中央高地。用 STEP 面外环及内环端点连线检查点是否在面内，按面边界排除 `(−2, 1)` 和 `(2, −1)` 两点。余下 14 点距最近边界连线均超过 315 mm，距曲线边的端点连线均超过 1.06 m。仅在这些面内，用装配后 STEP 的 `PLANE` 原点及法线独立求交。可用下式复核，Y 和 Z 均以毫米计算。

```text
大地面 Z =  −1 − |Y| × tan(1.5°)
中央高地 Z = 299 − |Y| × tan(1.5°)
```

以 Z = 4 m 为起点垂直向下测距。使用 MuJoCo 4.1.0 空场模型，在内存中将透明度临时设为 1 以允许射线命中不可见碰撞体。分别对组 2 的 131 个视觉几何、组 3 的 56,764 个碰撞几何调用 `mj_ray`。[Embree 路径](../../../arena/fast_depth.py)另读未减面的 `uc-source.glb`。下表为实测标高减 STEP 标高。

| 路径 | 最小差值 | 最大差值 |
|---|---:|---:|
| MuJoCo 视觉 | −0.000008210 mm | +0.000007645 mm |
| Embree 静态场地 | −0.000281429 mm | +0.000481511 mm |
| MuJoCo 上游碰撞 | +2.500847 mm | +2.500857 mm |

逐点查找上游 `collision_geoms.xml` 的几何与 `collision_assets.xml` 中对应网格。这 11 个网格的局部 Z 坐标只有 −0.0025 和 +0.0025 m。其几何中心与参考平面的竖向距离均小于 0.00001 mm。坡度为 1.5°，在固定 XY 位置，碰撞体上表面相对中面的竖向偏移为 `2.5 / cos(1.5°) ≈ 2.500857` mm，与观测相符。

## 0.4 校正结果

`arena/terrain.py` 中的 `_align_uc_decks` 仅选取满足大地面或中央高地截距、倾角、法线和厚度条件的 566 片静态碰撞片。竖直校正量为 2.5 mm 除以 1.5° 的余弦。修正后同一组 [14 个测点](uc-aligned.json) 的最大绝对标高差为 0.000011 mm 以内。回归用例为 `tests/test_terrain.py` 中的 `test_uc_static_geometry`，容差 0.001 mm。没有整体平移所有碰撞体。标高精度只适用于抽查的数字面。

## 复测当前版本

在项目根目录的 Python 环境运行下列代码可对照基线。需要本地 UC 源资产缓存及 Embree 依赖。若运行版本修改过碰撞体，最后一列会反映改动。逐点 JSON 保留初始读数。

```python
import json
from pathlib import Path
import mujoco as mj
import numpy as np
from arena.fast_depth import distances
from arena.terrain import build

baseline = json.loads(Path("docs/verification/v04/uc-points.json").read_text(encoding="utf-8"))
model = build("uc", "")
model.geom_rgba[:, 3] = 1
data = mj.MjData(model)
mj.mj_forward(model, data)
down = np.array([0., 0., -1.])
print("X_m Y_m STEP_mm Embree_mm visual_mm collision_mm")
for row in baseline["points"]:
    p = np.array([row["x_m"], row["y_m"], 4.])
    z = [1000 * (4 - distances("uc", p, down[None, :])[0])]
    for group in (2, 3):
        mask = np.zeros(6, np.uint8)
        mask[group] = 1
        hit = np.full(1, -1, np.int32)
        t = mj.mj_ray(model, data, p, down, mask, True, -1, hit)
        assert hit[0] >= 0 and t >= 0
        z.append(1000 * (4 - t))
    print(*p[:2], row["step_z_mm"], *np.round(z, 7))
```

此抽检没有覆盖所有三角形、接缝、斜坡过渡、动态机构或轮地接触响应。小数位用于复核数字模型，现场精度还受到图纸公差、拼装、材料和受力形变影响。不能将局部 2.501 mm 的偏差直接用于全场平移。
