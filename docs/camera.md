# 车载相机与标定板

打开「传感器」的相机页，选一台车和一个相机配置。静止时开启跟随镜头的标定板，画面应出现一张黑白方格板，识别结果为 `42`。切换为定点标定板后左右平移，图案会在画面中移动。继续驶离或让障碍物遮挡它，识别结果应消失。定点板仅在这个客户端的相机画面出现，不参与物理碰撞。关闭后再次选择定点模式会重新放置。

「原尺寸 PNG」按配置重新渲染单帧，默认输出 3072 × 2048。标定板识别只在降采样预览运行。该输出尺寸不代表相机满帧率，也没有实物传感器的读出时序。

## 三个相机配置

| 配置 | 原始尺寸 | 预览尺寸 | 针孔水平视场 | 参数依据 |
| --- | --- | --- | --- | --- |
| MV-CS060-10UC-PRO | 3072 × 2048 | 384 × 256 | 66.26° | 本地标定的内参与五项畸变。同一分辨率下的硬件最大帧率为 59.6 fps，见[海康机器人 CS 系列产品表](https://www.hikrobotics.com/en/machinevision/visionproduct/?id=134&pageNumber=2&pageSize=50&showEol=false&typeId=78)。 |
| MV-CA013-A0GM | 1280 × 1024 | 320 × 256 | 75.05° | 黑白，假设配 4 mm 理想镜头。 |
| MV-CA013-A0GC | 1280 × 1024 | 320 × 256 | 42.01° | 彩色，假设配 8 mm 理想镜头。 |

后两款使用[海康机器人 CA013-A0GM/C 规格书](https://www.hikrobotics.com/en2/source/vision/document/2026/12/4/MV-CA013-A0GMC_GigE_Area_Scan_Camera_datasheet_20250812_5866.pdf#page=2)的 4.8 μm 像元和全幅最大帧率 92.8 fps。示例镜头将焦距除以像元尺寸，主点放在画面中心，畸变设为零。所有配置的 `fps` 字段表示厂商给出的硬件上限。面板以较低频率采样，实际帧率取决于浏览器与设备负载。

首项只保留型号、分辨率、内参与畸变。标定时使用手动可调镜头，这套内参适用于采集时相同的镜头设置、裁剪范围和图像方向。预览以标定图像坐标为准。换镜头、调焦或更改图像方向后需要复核。当前没有实测相机相对车体的安装位姿，沿用样车坐标系中的 (0.16, 0, 0.21) m 与下俯 8°。不包含实际驱动、Bayer 采样、去马赛克、自动曝光、运动模糊或硬件同步。

## 如何产生画面

1. 浏览器读取正在显示的车辆位姿，在 Three.js 创建独立的离屏相机，隐藏本车。相机跟随车体的平移与姿态，观战镜头的拖动不会改变它。车辆位姿经过客户端平滑处理。
2. 按配置的非中心主点与焦距设置视锥，四周额外渲染 24 个预览像素。根据 [OpenCV 五参数畸变模型](https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html)对输出像素反向查找针孔图像采样位置。再施加相对亮度和合成噪声，生成顶行在前的 RGBA8 图像。
3. 14 cm 见方的临时测试板初始放在光轴前方约 42 cm。开源 [js-aruco2 2.0.0](https://github.com/damianofalcioni/js-aruco2) 从图像像素解码 `ARUCO_MIP_36h12` 字典，使用零容错匹配。界面只报告指定标定板。无图案、遮挡、过暗或图案移出视野均可能导致未检出。画布保存输入图像，识别结果另行返回。
4. 渲染完成后恢复主镜头可见性和渲染目标。关闭面板时调用 `dispose()` 释放离屏资源。

项目在 [web/vendor/aruco](../web/vendor/aruco/) 保留 [npm 2.0.0 版本](https://www.npmjs.com/package/js-aruco2/v/2.0.0) 的 `src/cv.js` 和 `src/aruco.js`，已合并文件并将模块入口改成 ES Module。原始[许可声明](../web/vendor/aruco/LICENSE.txt)随包发布。浏览器无需连接互联网或申请相机权限。

## 配置与接口

[配置表](../profiles/camera/catalog.json)对应 [camera.js](../web/camera.js) 的 `cameraProfiles`。客户端内嵌相同数组，修改时保持两处一致。离线测试会核对内容、采样边界及浮点参考解残差。仅填写公开型号和光学参数，避免将完整标定档案放进网页。

| 字段 | 约定 |
| --- | --- |
| `K` | 依序为 fx、fy、cx、cy，单位是原始分辨率下的像素。左上首个像素中心坐标为 (0, 0)。 |
| `D` | 依序为 k1、k2、p1、p2、k3。 |
| `scale` | 宽、高按相同比例缩小，需整除原始尺寸。 |
| `mono` | 为真时，将线性 RGB 转为灰度。 |

```js
import {CameraLab, cameraProfiles} from './camera.js';
const lab = new CameraLab(arena, canvas);
const result = lab.frame(0, cameraProfiles[0].id, 'fixed', {
  exposure: 1, noise: 1, distortion: 1
});
lab.dispose();
```

第一个参数是从零开始的车辆下标。第三个参数支持 `true` 跟随、`'fixed'` 定点和 `false` 关闭。`exposure` 是 0 至 4 的相对亮度系数，`noise` 是 0 至 10 的合成噪声倍率，`distortion` 是 0 至 1 的畸变权重。三者默认均为 1。数值不代表真实曝光时长、增益或信噪比。尚未加载车辆时返回 `null`，其余情况返回 `width, height, hfov, elapsed, id, corners`。计时单位为毫秒。四角坐标以预览像素计，未检出时 `id` 为 `null`，`corners` 为空数组。

## 复测

在项目根目录用项目 Python 运行 `python -m unittest discover -s tests -p test_camera.py -v`。两项检查无需图形界面。另可用临时环境独立运行浏览器测试，以下为 macOS 示例。Linux 使用对应的物理环境路径。

```sh
D=$(mktemp -d)
python3 -m venv "$D/env"
"$D/env/bin/python" -m pip install playwright==1.53.0
export PLAYWRIGHT_BROWSERS_PATH="$D/pw"
"$D/env/bin/python" -m playwright install chromium --only-shell
"$D/env/bin/python" tests/test_camera_browser.py --physics .venv-Darwin/bin/python
```

浏览器测试将三张场地的 MuJoCo 初始状态传给页面。已用 Chromium 和 SwiftShader 检查 UL 3V3 的 6 个席位、UL 1V1 的 2 个席位及 UC 的 10 个席位。三个场地均验证了三套配置下的正常识别、关板与零曝光反例，以及定点板的横移、出视野与重新进入。UC 使用轻量显示几何。该测试未测量 实物镜头或设备时延。

## Hikvision 外部预设

所有席位都可以依次选择「传感器」「相机」「Hikvision · 外部配置」查看标定板。修改 [camera-hikvision.json](../profiles/camera-hikvision.json) 后重新打开传感器面板。服务端重新读取配置，按当前观察席位选择安装参数，仅向预览发送数值子集。混编时切换观察席位也会重新选择参数。配置缺失或无效时仍可选择内置镜头。此选项独立于操作手镜头、机器人控制和 MuJoCo 物理模型。

| 字段 | 取值依据 |
| --- | --- |
| 参考仓库 | `crosstunnel-infantry` 的 `828d42885556acfbd530a345ff9c9a01de331af1`，`tools/windows/operator_config.example.json`、`EcatV2_Master/src/application/basic_move/scripts/ssh_input_receiver.py` 提供 V4L2 流示例 640 × 480、15 fps。未找到对应 Hikvision 实测矩阵、畸变、延迟或安装测量值。 |
| `width`、`height` | [MV-CA016-10UC 参数表第 2 页](https://www.rmaelectronics.com/content/HikRobot/CameraDatasheets/MV-CA016-10UMUC.pdf#page=2)，IMX273，1440 × 1080，像元 3.45 µm。 |
| `intrinsics` | 6 mm 镜头假设，焦距换算为 1739.13 px，主点取图像中心。单位为原尺寸像素。 |
| `distortion` | 按 `k1,k2,p1,p2,k3` 顺序，默认理想镜头。无实测值，`metadata.calibrated` 为 false。 |
| `mounts` | `sentry`、`cross`、`sample`、`heavy` 各有一项。相对于标定预览镜头的局部平移（米）和旋转（度），局部轴为右、上、后。平移后按 Z、Y、X 顺序应用 yaw、pitch、roll。初值为恒等变换。 |
| `fps`、`latency_ms`、`noise` | 30 fps、33 ms 和零噪声为可替换的仿真假设。标定面板保持原有刷新节奏和独立噪声滑条，不模拟采集队列及测距。 |

[加载器](../arena/camera_config.py) 每次调用都读取文件。显式路径优先于 `RM_CAMERA_CONFIG`，其次为项目默认文件。可以用字典覆盖单个参数，其他字段保留原值。直接调用遇到非法值会报错。文件路径和元数据只保留在服务端。

```python
from arena.camera_config import load_camera_config

camera = load_camera_config(profile='sentry')
other = load_camera_config('/tmp/lab.json', profile='cross', overrides={'fps': 45})
temporary = load_camera_config({'latency_ms': 0}, profile='cross')
```

在任一车型中选择默认外部配置，标定板自检预览为 360 × 270，标记编号为 42。此检查验证的是浏览器标定板图像和参数加载，不能校验实物镜头的精度。

## 操作手视角的装甲视觉

按 **O** 自动订阅当前驾驶或观战席位的模拟相机。**N** 开关本窗口的视觉显示。退出视角时取消订阅，其他观众和自主哨兵仍可使用同一相机。没有驾驶员且导航关闭时，房间时钟停止，相机只处理静止画面。回放不运行实时识别。

红方 01 哨兵自主运行时，操作手订阅复用自主相机最近一次输出。导航暂时停止采图时，单独按 **O** 不会补拍。需要调整采样频率时，可复制 [camera-hikvision.json](../profiles/camera-hikvision.json)，把顶层 `fps` 从默认 30 改成所需正数，并以 `RM_CAMERA_CONFIG` 指向副本再重启服务。浏览器刷新率、物理时钟和 800 × 600 检测分辨率独立于此参数。

服务端关闭 MuJoCo 光源阴影，保留 4 倍离屏抗锯齿以保留细灯条边缘。浏览器由 Three.js 独立绘制场馆和接触阴影。实时哨兵在采集时保存场景和本机相机姿态，通常在约 8 ms 后由原线程完成读回和识别。测量仍按采集时刻和原定延迟交付，下一帧不会覆盖待处理的场景。

在项目根目录运行 `python -m tools.perf_ticks`，按手动、自主、自主加操作手三种模式各计时 2,500 个物理步。结果分别记录渲染器初始化、单帧渲染、单步和状态发布间隔。计时从场地加载和入席后开始，包含第一步，发布间隔在服务器上测量。实时服务在初始化自主相机时记录 GL 厂商和渲染器。设置 `RM_SIM_PERF=1` 可在有用户时每约 5 秒记录物理步、延后处理的视觉帧和扫描的峰值耗时，数据只写服务日志。

[双机计时原始记录](verification/perf/ul3-pacing.jsonl) 在 Mac 的图形登录会话和联想的用户级 EGL 服务环境中各运行同一脚本。每行是一种模式，`e3c8ad0` 为基线，`optimized` 为本次改动。首次创建 GL 上下文的开销在基线自主首步中，优化后移到场地加载。手动模式加载后不采图。单次短测中的最大耗时会受到系统调度和并发负载影响。

[混编训练室实拍](screenshots/sentry/ul3-operator-armor-vision.png)中，青色框标出最多四个通过分类器的标记，标签显示置信度和距离。绿色十字是当前卡尔曼估计，黄色菱形是 200 毫秒后的预测。上方状态栏显示相机型号、权重状态、配置帧率和模拟延时。操作手镜头保留 62° 垂直视场，叠加层根据当前浏览器镜头重新投影。

驾驶哨兵或过洞步兵时，**J** 切换本席的「视觉辅瞄」状态，离席、断线或重置时清除。V1.2 默认启用两种车型共用的仿真辅瞄接口。退出操作手视角后，**J** 恢复补给兑换。

## MuJoCo 离屏图像中的车身标记

车辆阵亡或停用时，仿真器将四面装甲上的八根灯条切换为无自发光的深灰色。复活或重置后恢复队色。识别器只看本车 RGB 图像。相机延迟队列中可能还有熄灯前的画面，最后一次检测后，卡尔曼估计会保留至 `max_coast_s` 超时。

四种车型共用 [RGB 检测与跟踪模块](../arena/armor_vision.py)。四块标记随车身运动，独立子体不参与质量、惯量或接触计算。每个席位都可以用本车的 `cart.armor_vision(team)` 创建实例，红方取 0，蓝方取 1。每个实例持有自己的离屏渲染器，用完后调用 `close()`。

每个仿真步调用 `vision.update(data, now_s)`，时间单位为秒。系统按相机帧率采样，在采集时把测量值转换到世界坐标，等待 `latency_ms` 后按采集时间更新滤波器。输出的 `pos_world` 是当前可见标记中心的估计位置，`vel_world` 是对应的速度。遮挡后 `raw_detections` 可为零，滤波器仍能在 `max_coast_s` 内短时外推。`vision.predict(now_s, dt_ahead)` 返回未来位置和速度，未确认或超时则返回 `None`。重置仿真时调用 `vision.reset()` 清空队列。

| 创建参数 | 环境变量 | 默认文件 |
| --- | --- | --- |
| `camera_config` | `RM_CAMERA_CONFIG` | [相机预设](../profiles/camera-hikvision.json) |
| `detector_config` | `RM_ARMOR_CONFIG` | [检测、标记尺寸和滤波参数](../profiles/armor-detector.json) |
| `weights_path` | `RM_ARMOR_MODEL` | 检测配置指定的 [NumPy 权重](../local-models/armor-detector-weights.npz) |

显式路径优先。相对权重路径以项目根目录为基准。重新创建实例即可读取新配置，也可以用 `vision.classifier.load(path)` 单独重载权重。默认渲染尺寸为 800 × 600，焦距与主点从相机文件按比例换算。检测结果只反映仿真场景和所用预设。

在项目根目录运行 `python -m tools.train_armor_detector` 重新训练。训练集与验证集分别生成整帧，按合成场景的投影位置标注。验证计入灯条配对阶段的漏检。精确率或 F1 低于 0.95、召回率低于 0.92 时保留原权重。可用 `RM_ARMOR_MODEL` 指定独立的输出文件。运行 `python -m unittest discover -s tests -p 'test_armor_vision*.py'` 检查实景渲染、遮挡、时延和数据隔离。运行 `python -m unittest tests.test_operator_vision` 覆盖四种车型、两队和混编订阅。安装 Playwright 和 Chrome 后，将 `OPERATOR_PYTHON` 设为本项目 Python 解释器路径，运行 `node --test tests/test_operator_vision.mjs` 启动临时本地房间并检查操作手视角。可用 `OPERATOR_SCREENSHOT` 指定截图路径。
