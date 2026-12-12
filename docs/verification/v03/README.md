# 电脑端 0.3 验证记录

2026-12-12。联想 ThinkBook 16p G5 IRX，Ubuntu 22.04，i9-14900HX、32 GB RAM、RTX 4060 Laptop 8 GB。浏览器与负载发生器在 Mac 上。测试房独立运行，无真实裁判设备和机器人连接。

## 两台 Odin1 同时请求完整网格

每场保留所有车的独立 WebSocket 输入，前进、后退交替。每方第一台按 15 Hz 请求静态地形测距。测量前预热一次，单次 240 × 180 条射线，返回 86,400 字节无符号整数径向距离。有效点会随视角变化。统计成功完成的请求次数和对应的不同物理快照。P95 包括局域网往返、服务排队、计算与读取，不包含浏览器绘图。双路正文约 20.74 Mbit/s，另有协议和房间流量。

| 场地 | 行驶车数 | 每路实际到达 Hz | 双路请求 P95 | 估算物理 Hz |
|---|---:|---:|---:|---:|
| UL 1V1，15 秒 | 2 | 15.0 / 15.0 | 30.4 ms | 501.1 |
| UL 3V3，15 秒 | 6 | 15.0 / 15.0 | 35.5 ms | 500.0 |
| UC，15 秒 | 10 | 15.0 / 15.0 | 25.4 ms | 500.6 |
| UC，另测 30 秒 | 10 | 15.0 / 15.0 | 31.8 ms | 500.9 |

物理步长固定 2 ms。上表按约 30 Hz 的状态包首尾时间估算物理频率，轻微高于 500 属于取样边界误差。UC 延长测试中服务器进程 RSS 峰值约 3.76 GiB，数据采集的中段 22 秒使用约 0.69 个逻辑核的 CPU 时间。初次切图占用更高。这是此配置下服务进程的实测值，不包含操作系统、图形客户端、定位算法或 UE5。双雷达为负载假设，服务器没有锁定席位。

[三场次完整网格](two-native.json) · [UC 延长](uc-30s.json) · [联想进程逐秒读数](uc-process.json) · [双路低带宽](two-lidar.json) · [早期全员低带宽试验](room-lidar.json)

复测只在空的专用房间运行，会依次换图并清场。服务端和压力客户端可以在两台可信电脑上运行，替换为可访问的测试地址。

```sh
python -m tools.room_check --dedicated-url http://127.0.0.1:8774 --seconds 15 --sensors --lidar-seats 2 --lidar-hz 15 --native --output results/two-native.json
```

## 电脑图形端

- [Mac 单元测试](mac-tests.log) 41 项通过。[联想测试](lenovo-tests.log) 40 项通过，1 项依赖相邻原始 C++ 工程的可选比对已在 Mac 上完成。
- [WebKit 18.5](webkit-desktop.log) 和 [Chromium 138](chromium-desktop.log) 各自从 Mac 连接联想隔离房间。验证两种内置控制器和本地文件加载、失焦复位、错误模块拒绝、三种点云配置、完整网格下载、相机标定板与关闭反例、3072 × 2048 PNG、录像和比分差异导出。队内移动模块 128 组键位最大绝对输出误差约 5.26 × 10⁻⁸。记录的单个刷新窗口分别为 11.6 和 6.4 Hz，Chromium 使用 SwiftShader。浏览器绘图可能跟不上服务端供帧频率。
- [离屏相机测试](camera-tests.log)覆盖三张图 18 个出生席位和三份相机配置。缺少实物相机安装位姿、Odin1 原厂标定及同场地对照采样，未评估 1:1 误差。Windows 和 UE5 未实测。
- [WebKit 点云](../../screenshots/desktop-cloud.png) · [相机](../../screenshots/desktop-vision.png) · [比分对照](../../screenshots/desktop-review.png)。截图中的分数来自测试记录。

复测脚本为 [test_desktop_browser.py](../../../tests/test_desktop_browser.py)。需装 Playwright 和对应引擎，在临时 UL3 标准样车房间运行，例如 `python tests/test_desktop_browser.py --dedicated-url http://127.0.0.1:8774 --output results/screens --engine chromium`。它会覆盖该测试房的 UL3 标准样车录像。
