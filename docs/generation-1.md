# 过洞步兵 · 第一代版本

第一代支持桌面驾驶、四轮控制、被动悬挂、多人同场和场地交互。应用版本 0.5.0，Git 标签 `gen1`。服务器和客户端使用同一份仓库，只有服务器计算物理。

## 看到的车与实际参与计算的部分

| 部位 | 第一代实现 | 待标定项 |
|---|---|---|
| 底盘 | 29 类、112 个装配实例。外观由 STEP 网格转换。碰撞采用简化盒体与四个全向轮等效球面 | 多实体相交体积、轮面摩擦、尺寸公差 |
| 行走 | 右前 RF、左前 LF、左后 LR、右后 RR 各有一个独立 MuJoCo 执行器。轮端反馈每 2 ms 读取一次 | 转子惯量与电池、电调损耗 |
| 悬挂 | 四角独立被动滑动。每角等效刚度 3500 N/m、阻尼 95 N·s/m、行程 −12 到 +20 mm | 这三项均为仿真假设，需实测 |
| 车顶 | 三件上层电子件保留在图纸位置，计入质量。另加原创固定观察舱、支撑和车号用于显示 | 观察舱没有附加质量、动力关节和碰撞体。车载相机沿用模拟安装位 |
| 控制 | 从 [crosstunnel-infantry 的固定提交](https://github.com/NYUSH-Robotics-Club/crosstunnel-infantry/tree/828d42885556acfbd530a345ff9c9a01de331af1) 提取键盘与四轮控制表达式并分别编译 | 未运行整车固件或真实总线，未接入瞄准、发射或判伤 |

按 **M** 或点击「电机」查看模拟输出轴的目标转速、实际转速、力矩和悬挂压缩量。标题中的 C++ 表示正在运行固定的 C++ 行走代码。Apple Silicon Mac 和 x86-64 Ubuntu 已测试。其他平台或库校验失败时使用 Python 等价实现，面板会显示 Python。按 **O** 进入操作手视角，再按 **O** 退出。双客户端默认左侧 WASD、Q/E、左 Shift、空格，右侧方向键、J/K、右 Shift、回车。

## 质量和几何

底盘模型估重 **9.672 kg**。车体坐标前、左、上为正，初始轮心平面上方 65 mm 为原点。模型质心相对原点约为 (−14.8, 5.0, −52.6) mm。

| 类型 | 总质量 kg | 依据 |
|---|---:|---|
| 铝合金 | 2.570 | 实体体积乘 2700 kg/m³ |
| 碳板 | 1.655 | 实体体积乘 1550 kg/m³ |
| 四个行走电机 | 1.460 | [原厂 M3508 P19](https://www.robomaster.com/zh-CN/products/components/general/M3508) 每个 365 g，改装减速箱采用整件替代值 |
| 全向轮复合材料 | 1.328 | 等效密度假设 1510 kg/m³ |
| 钢件、PCB、聚合物 | 0.703 | 使用逐类密度假设 |
| 电池、电源、外围模块等 | 1.956 | 整件估算，电池暂借用 [RoboMaster 650 g 规格](https://www.robomaster.com/zh-CN/resource/pages/announcement/1785) |

各质量项只计一次。底盘估重不代表完整机器人的称量值。见[材料依据](mass-sources.md)、[分配表](../profiles/cross-assembly.json)和[逐件预算](../local-models/cross-budget.json)。

物理轮半径为 76.5 mm，半轮距和半轴距均约 227.02 mm。四轮控制代码保留上游 70 mm 和 270 mm。UL 3V3 无阻挡路段依次作全速直行、制动、左移和转向，直行末速 0.982 m/s，左移末速 0.981 m/s，转向末速约 1.557 rad/s。对应控制指令分别为 0.90 m/s、0.90 m/s 和 1.20 rad/s。几何差异会直接改变实测响应，尤其是转向。UC 斜坡零目标时仍可能缓慢滑移。

## 验收记录

[独立源码对照](verification/gen1/source-comparison.json)覆盖 128 种输入组合和 21,760 个时间步，超出容差 0 步。另有[底盘场景测试](../tests/test_cross_world.py)覆盖四路单独施力、空地移动、两车碰撞、两个驾驶席互不串控、重置、车型切换和访问限制。

[联想 Ubuntu 实测](verification/gen1/lenovo-load.json)每场采样 6 秒。两台车各请求 15 Hz、每帧 240 × 180 的静态场地深度数据。下表为短时平均值。物理步频按仿真时间与墙钟时间折算，客户端绘制帧率另计。

| 训练场 | 车辆 | 物理步频 Hz | 两路雷达回传 Hz |
|---|---:|---:|---:|
| UL 1V1 | 2 | 499.7 | 13.50 / 13.83 |
| UL 3V3 | 6 | 499.3 | 13.17 / 13.17 |
| UC | 10 | 503.2 | 13.67 / 13.67 |

Mac 双 WebKit 页面同时接入联想测试房间。红方 01 前进时四轮约 43 rpm，蓝方 01 转向时依次约 +31、−31、−31、+31 rpm。同时制动后，八个转速显示均为 0.0 rpm。Mac 全量测试 98 项通过。联想 94 项通过，未安装相邻参考代码库的 4 项旧接口对照跳过。Windows 仅提供启动入口，未做本机验收。

## 复现

在仓库根目录执行。第一次运行需要网络下载依赖。车架重建使用仓库内的筛选后几何，无需原始 STEP。

```sh
uv run --locked --python 3.12 python -B -m unittest discover -s tests -v
uv run --locked --python 3.12 --with fast-simplification==0.2.0 python -B -m tools.build_cross local-models/geometry
```

[提取方法](cad-extract.md)与[编译方法](cross-motion.md)供需要重建源输入的开发者使用。原始整车 STEP、个人设备凭据、私人比赛存档和虚拟环境不随仓库分发。运行时浏览器只读取显示模型和允许的静态资源。共享局域网房间时请保护加入密钥。

## 第三方内容

- [场地来源、转换方法与许可](../fields/README.md)及 [UC 原始许可](../fields/UC-LICENSE.txt)。
- 客户端保留 [Three.js](../web/vendor/LICENSE) 和 [js-aruco2](../web/vendor/aruco/LICENSE.txt) 的许可文件。
- 键盘与底盘行走部分来自 NYUSH Robotics Club 的队内控制项目。源版本、选取范围、验证方法见[行走控制](cross-motion.md)。随包提供的两平台离线库仅包含所选行走计算及适配层。
- Windows 启动工具 uv 0.13.15 的许可见 `runtime/LICENSE-APACHE` 和 `runtime/LICENSE-MIT`。本项目没有为其他作者的作品另行授予许可。
