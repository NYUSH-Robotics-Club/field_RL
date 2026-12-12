# RMUC 2027 六个静态场地子件的顶点核对

对[高校赛务发布的场地图纸](https://bbs.robomaster.com/article/1970956?source=9)和[项目采用的第三方场地归档](https://github.com/CosmosMount/rmuc2027_mjarena/tree/ffd1eb7d1d1a2d1654125d8f316fdb0fdac6d001/rmuc2027_mjarena/arena_mjcf)做了单向比对。官方 STEP 中选取的 4,692 条拓扑顶点记录，在归档的原始视觉网格中均可找到距离小于 0.001 mm 的顶点。原始坐标按 0.00001 mm 取整后共 4,360 个不同位置。最近顶点距离中位数为 0.000147 mm，95 分位数为 0.000453 mm，最大值为 0.000569 mm。

这些数值描述的是两个数字模型在抽取位置上的坐标一致性。比对未覆盖三角面内部、曲面的离散误差、碰撞代理、客户端简化网格或比赛现场，也没有反向排查视觉模型多出的几何。不能据此声称整场地达到相同精度。

## 输入和版本

- [官方 RMUC2027_V1.0.0.stp](https://hz-rm-bbs-web-prod.oss-cn-hangzhou.aliyuncs.com/080ae7230f6c469c9bec9d2c892797b61791994813953/RMUC2027_V1.0.0.stp) 为 653,443,279 字节，实测 MD5 与官方帖附件标注一致，均为 `3d3d6a411f44e9a4983794261b3f0bf7`。实测 SHA-256 为 `a5ad3ede3b7674fc98f2e73b71717216383cb2b4b5dcdbe900c2038918bea8e0`。
- 本地 `.cache/ffd1eb7d1d1a2d1654125d8f316fdb0fdac6d001.zip` 的 SHA-256 为 `d12b272b7600b5b39b4ee980d269545c62828ca44aa085031d05a55d4a950deb`。比对读取其中 131 个 `visual_*.msh`，共 2,020,299 条顶点记录。
- 归档内 `provenance.json` 列出的上游 CAD 文件为 `RMUC2027_V1.step`，大小 659,052,845 字节。其记录的 SHA-256 为 `a04b6c9e7b337071ba06c9e0a81792d17369d721c7b593b638de2b04cc24333e`。这条信息由归档提供，本次直接拿官方 STEP 与视觉顶点核对。

## 结果

下表是选定子件顶点在归档视觉坐标系内的轴对齐包围范围，单位均为毫米。子件名称取自官方文件装配记录。地板跨度约为 27,999.991 × 16,003.131 mm，包围范围包括结构边缘，不能当作车辆可通行净宽。

| 子件 | 顶点记录数 | X 范围 | Y 范围 | Z 范围 | 最大最近点距离 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 战场大地面 | 936 | −13999.996 … 13999.996 | −8001.566 … 8001.566 | −301.000 … 0.000 | 0.000569 |
| 中央高地地面 | 1188 | −4208.362 … 4208.362 | −5410.000 … 5410.000 | −142.638 … 300.000 | 0.000242 |
| 红方梯形高地 | 725 | −1398.720 … 10899.996 | −7504.557 … −2891.874 | −197.239 … 299.694 | 0.000525 |
| 蓝方梯形高地 | 721 | −10899.996 … 1398.720 | 2891.874 … 7504.557 | −197.239 … 299.694 | 0.000506 |
| 红方公路 | 561 | −1982.274 … 10500.004 | 3254.533 … 7522.843 | −197.239 … 944.791 | 0.000475 |
| 蓝方公路 | 561 | −10500.004 … 1982.274 | −7522.843 … −3254.533 | −197.239 … 944.791 | 0.000475 |

## 方法与复核代码

1. 读取官方装配关系 `NEXT_ASSEMBLY_USAGE_OCCURRENCE` 中的子件名，由 `ITEM_DEFINED_TRANSFORMATION` 确认装配平移。地板采用实体 #24852，中央高地采用 #1782087 和 #2624875，梯形高地采用 #2643660、#2643692、#3757434 及 #3776096、#3776129、#3782132，公路采用 #3797446、#3797501 及 #3813268、#3813323。两处梯形高地的父级平移相互抵消。中央高地相对顶层装配 Z 平移 −2.877643492631 mm，省略量级在 10⁻⁸ mm 的横移和 10⁻¹⁴ rad 的旋转。
2. 选取下方代码限定的 STEP 实体编号范围，只取 `VERTEX_POINT` 指向的 `CARTESIAN_POINT`，排除构造辅助点。以地板 X、Y 包围盒中心和最高 Z 为基准平移，保留原轴向。坐标单位统一为毫米。
3. 按 X 坐标排序检索所有原始视觉顶点，先筛选 X 差小于等于约 1 mm 的候选，再比较三维欧氏距离。每个最近点距离都小于 1 mm，因此窗外不可能有更近的点。这里允许不同记录对应同一视觉顶点，不检验三角形连通性。

以下 Python 代码已用同一份内存中的官方文件复算，依赖 NumPy。脚本仅读取两个本地输入。将其保存为 `check_vertices.py` 后可用 `python check_vertices.py RMUC2027_V1.0.0.stp .cache/ffd1eb7d1d1a2d1654125d8f316fdb0fdac6d001.zip` 运行。实体编号和平移只适用于上述哈希对应的版本。

```python
from hashlib import sha256
from pathlib import Path
import re
import sys
import zipfile

import numpy as np

parts = [
    ("floor",      326,  24846, 0.0),
    ("center", 1754848,1782084, -2.877643492631),
    ("red_hi", 2624880,2643654, 0.0),
    ("blue_hi",3757450,3776090, 0.0),
    ("red_rd", 3782150,3797440, 0.0),
    ("blue_rd",3797520,3813262, 0.0),
]
origin_mm = np.array([.007206605, 1624.3436765, -1640.343675])

def audit(step, archive):
    assert sha256(step).hexdigest() == "a5ad3ede3b7674fc98f2e73b71717216383cb2b4b5dcdbe900c2038918bea8e0"
    assert sha256(Path(archive).read_bytes()).hexdigest() == "d12b272b7600b5b39b4ee980d269545c62828ca44aa085031d05a55d4a950deb"
    points, refs = {}, {}
    for m in re.finditer(rb"#(\d+)=(CARTESIAN_POINT|VERTEX_POINT)\(([^;]*)\);", step):
        i = int(m[1])
        if not any(lo <= i < hi for _, lo, hi, _ in parts):
            continue
        if m[2] == b"VERTEX_POINT":
            refs[i] = int(re.search(rb"#(\d+)", m[3])[1])
        else:
            raw = m[3].replace(b"\r\n", b"").rsplit(b"(", 1)[1].rstrip(b")")
            points[i] = [float(x) for x in raw.split(b",")]

    rows = []
    with zipfile.ZipFile(archive) as z:
        for name in z.namelist():
            if "/visual_" in name and name.endswith(".msh"):
                buf = z.read(name)
                n = int(np.frombuffer(buf, dtype="<i4", count=1)[0])
                rows.append(np.frombuffer(buf, "<f4", n*3, 16).reshape(-1, 3))
    mesh = np.concatenate(rows).astype(float) * 1000
    assert len(rows) == 131 and len(mesh) == 2020299
    mesh = mesh[np.argsort(mesh[:, 0])]
    all_p, all_d = [], []
    for label, lo, hi, dz in parts:
        p = np.array([points[r] for i, r in refs.items() if lo <= i < hi])
        p = p + [0., 0., dz] - origin_mm
        left, right = np.searchsorted(mesh[:, 0], [p[:, 0]-1, p[:, 0]+1])
        distances = []
        for q, a, b in zip(p, left, right):
            assert a < b
            distances.append(np.linalg.norm(mesh[a:b] - q, axis=1).min())
        assert max(distances) < 1
        print(label, len(p), p.min(0), p.max(0), max(distances))
        all_p.append(p)
        all_d.extend(distances)
    print(len(all_d), len(np.unique(np.round(np.concatenate(all_p), 5), axis=0)))
    print(np.quantile(all_d, [.5, .95, 1.]))

if __name__ == "__main__":
    audit(Path(sys.argv[1]).read_bytes(), sys.argv[2])
```
