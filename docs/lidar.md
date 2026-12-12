# 车载场地测距

默认按留形科技 **Odin1 标准版** 的 dToF 视场生成静态场地点云。测量覆盖地面、坡道、围墙和固定障碍。各车共用场地网格，车身、车轮、其他车辆和界面标记不进入测量模型。输出适用于校验坐标变换、地形感知和点云显示。

## 双车在线测距

电脑端默认对两款 Odin1 启用完整角度网格，按 15 或 10 Hz 上限刷新。在「传感器 → 点云」取消完整网格可改为低流量预览。图上隔行隔列抽稀显示，JSON 下载包含本帧所有有效 xyz 点和完整网格的 `range_mm`。只有点云页打开时才持续请求。联想实测见[双车压力记录](verification/v03/README.md)。

完整网格用 [Embree](https://www.embree.org/) 和 [embreex](https://github.com/trimesh/embreex) 4.4.0.post1 的 CPU 光线求交，使用校验过的场地高精度 GLB。低带宽档用 MuJoCo 的场地几何。两种网格会有细部差异。车辆运动都由同一个 MuJoCo 世界计算。两路独立请求，采样时刻可能不同。

- `GET /api/depth?seat=0&profile=odin1` 返回 86,400 字节小端 uint16，行优先径向距离，单位毫米，零为无回波。响应头 `X-RM-Depth` 是 JSON，含 `rm.depth.v1`、网格视场、仿真秒、场地、位姿和 IMU。Python 使用 `np.frombuffer(body, dtype="<u2").reshape(180,240)`。
- `truth` 是车体仿真真值。IMU 为车体原点、车体系下的理想比力（m/s²）与角速度（rad/s），来自最近一个 2 ms 动力学步。没有模拟传感器杆臂、偏置漂移或厂商定位。两端都以仿真真值采样环境。
- 离线 `Scanner(world, "odin1", native=True, accelerated=True)` 可选择相同的 GLB 后端。

## 资源包

| 选择键与规格来源 | 水平视场 | 仰角范围 | 模拟量程 | 预览采样 | 参考帧率 | 模拟径向噪声 σ |
|---|---:|---:|---:|---:|---:|---:|
| [odin1](https://manifoldtech.cn/products/odin1/) | 120° | −45° 至 +45° | 0.2–30 m | 40 × 30 | 最高 15 Hz | 3 cm |
| [odin1-lite](https://manifoldtechltd.github.io/wiki/odin_series/odin1lite/12.%20Technical%20Specifications_.html) | 120° | −45° 至 +45° | 0.15–25 m | 24 × 18 | 最高 10 Hz | 3 cm |
| [mid360](https://www.livoxtech.com/mid-360/specs) | 360° | −7° 至 +52° | 0.1–40 m | 90 × 12 | 典型 10 Hz | 2 cm |

- 三个上限均取厂家 10% 反射率条件下的标称值，实际适用光照不同。Odin1 标准版在室内 90% 反射率条件下标称可达 70 m。Odin1 系列竖直视场按光轴上下等分。MID-360 用规则角网格近似视场，实际非重复扫描轨迹尚未接入。
- 预览均使用等角单元中心。两款 Odin1 还提供在线及离线 240 × 180 网格，即每帧 43,200 条射线、间隔 0.5°。真实出厂射线方向需要该台设备的标定数据。
- 默认假定径向独立高斯噪声，标准差取公开规格中的参考数值，跨距离使用常数。这是工程简化。未拟合多径、材质、强光、时间漂移、逐点延迟或丢点分布。固定安装位置见 [配置目录](../profiles/lidar)，属于样车假设。调整 JSON 后需重启服务。
- 参考帧率用于桌面请求调度和噪声时间分组。系统按请求获取同一时刻的车体姿态并扫描，实际刷新受请求频率和机器负载影响。每次扫描使用单一刚体位姿，未合成运动畸变。

## 读取一帧

在项目目录使用已同步依赖的 Python 3.12 运行以下示例。默认扫描保留噪声。将 `noise=False` 用于几何误差检查。

```python
import numpy as np
from arena.world import World
from arena.lidar import Scanner

world = World("ul3")
lidar = Scanner(world, "odin1", native=True, noise=False)
sample = lidar.scan(0, organized=True)
xyz = np.asarray(sample["xyz"]).reshape(-1, 3)
ranges = np.asarray(sample["range_mm"]).reshape(sample["height"], sample["width"])
print(sample["t"], xyz.shape, ranges.shape)
```

在线预览请求为 `GET /api/lidar?seat=0&profile=odin1`，遵循房间访问控制。在线端使用隔离快照，避免在物理循环里扫描。离线回放可对 `World.frame()` 的同一帧调用 `Scanner("ul3", "odin1").scan_pose(seat, frame["t"], car["p"], car["q"])`。同一场地、同一配置建议复用扫描器。

| 字段 | 含义 |
|---|---|
| `t`、`frame` | 仿真秒和从零开始的噪声帧号。后者为仿真时间乘参考帧率后向下取整 |
| `profile`、`field`、`seat` | 资源包、场地、零起始驾驶席 |
| `width`、`height`、`rays`、`count` | 采样宽高、总射线数、有效回波数量 |
| `origin`、`q` | 传感器在世界系中的位置（米）和旋转四元数（wxyz），均为仿真真值 |
| `xyz` | 按行从左上到右下依次保留有效点，展平为 x、y、z 三元组。传感器坐标系中 +X 前、+Y 左、+Z 上，单位米 |
| `range_mm` | 离线 `organized=True` 和完整网格 JSON 返回，按网格逐行展平，0 表示无回波。数值为沿射线的径向距离，单位毫米 |

传感器坐标转世界坐标采用 `p_world = origin + R(q) @ p_sensor`。一条射线只保留最近交点，超出量程或加噪后越界的测量直接丢弃。噪声由资源包、驾驶席和帧号共同确定，可复现。相邻请求落在同一噪声帧时仍使用各自的车辆姿态。

## 校准与验证

本地接口的 `mount_m` 是底盘刚体系中的传感器平移，`rpy_deg` 依次为绕固定 X、Y、Z 轴的旋转角度，组合矩阵为 Rz Ry Rx。传入 `ray_table` 可替换等角近似。表形状须为 `(height, width, 3)`，与当前网格分辨率一致，每个像素提供传感器坐标系中的非零方向向量。构造器自动归一化，不读取设备或执行外部文件。

1. 用 `noise=False` 对比解析墙距及点云在地面上的投影，再检查安装位姿、左右方向与时间基准。
2. 若有实测标定表及同场景静态记录，按场地表面和距离分组，比较径向偏差中位数、绝对误差 P95 与无回波比例。当前没有该车的对照记录，无法给出实机还原误差。
3. 运行 `python -m unittest discover -s tests -p test_lidar.py -v` 检查量程、视场、姿态、噪声复现、标定网格与场地加载。UC 测试使用发行包内的缓存几何，缓存缺失时跳过。

以下为 MuJoCo 路径的基准。UL 复用 MuJoCo 场地几何。UC 从同一参考 MJCF 中仅编译 131 个可见网格，避免对 5 万余个隐藏接触几何体做射线求交。两套场地的测距曲面与浏览器简化模型局部可能不同。M2 Pro 上的本地样例测量使用独立场地模型，在各出生点轮换采样，分别取 11 次预览与 3 次全网格调用的中位数，不含初始化、网络及图形渲染。

| 模式 | UL 1v1 | UL 3v3 | UC |
|---|---:|---:|---:|
| Odin1 预览，1,200 束 | 0.34 ms | 0.39 ms | 18.47 ms |
| Odin1 离线，43,200 束 | 15.15 ms | 15.18 ms | 599.89 ms |

## 开源依据与边界

实际运行依赖 [MuJoCo](https://github.com/google-deepmind/mujoco) 的 `mj_multiRay` 批量求交和 NumPy。MuJoCo 源码采用 Apache-2.0。以下项目仅供接口核对或扩展评估，本模块没有复制其源码、模型权重和厂商 SDK。

- [留形科技 odin_ros_driver](https://github.com/manifoldsdk/odin_ros_driver) 的仓库[许可为 Apache-2.0](https://github.com/manifoldsdk/odin_ros_driver/blob/main/LICENSE)。驱动列出的原始点云还含强度、置信度和逐点时间。此处提供几何测距及仿真位姿，尚未模拟这些字段、厂商定位算法或 ROS 二进制消息。
- [Livox ROS Driver 2](https://github.com/Livox-SDK/livox_ros_driver2) 的驱动部分使用 MIT，第三方组件的许可见[项目声明](https://github.com/Livox-SDK/livox_ros_driver2/blob/master/LICENSE.txt)。
- [MuJoCo-LiDAR](https://github.com/discoverse-dev/MuJoCo-LiDAR) 提供 CPU、GPU 后端与多种扫描模式，采用 [MIT 许可](https://github.com/discoverse-dev/MuJoCo-LiDAR/blob/main/LICENSE)。正式接入 GPU 前需单独核对版本和几何误差。
