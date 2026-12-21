# RM Sim 2027 · V1.3

**NYUSH Robotics Club** · [快速开始](#快速开始) · [部署和回滚](deploy/README.md) · [队员连接指南](deploy/client/README.md) · [第一代历史版本](docs/generation-1.md)

**比赛房热更新**　内置哨兵、过洞步兵与「重装」可直接在 8765 比赛房刷写底盘程序、调整八项参数并按席回滚最近 12 版。见 [VS Code 任务和 CLI 命令](deploy/vscode/README.md#直接刷写-8765-比赛房)。UL3 默认混编中，哨兵占 0、3 席，过洞步兵占 1、4 席，「重装」占 2、5 席。可将 [heavy_ethercat.cpp](profiles/control/heavy_ethercat.cpp) 直接刷到席位 2。

## V1.3 版本说明

应用版本 **1.3.0**，Git 标签 `v1.3`。本版支持从带标注的 CAD 和控制器源码直接进入仿真试车。MuJoCo 在服务端推进比赛，浏览器用 WebGL 显示所选房间。

- **Real→Sim 与 Sim→Real**　[工程审计](docs/sim2real-audit.md)区分可导入的机械参数、运动代码和需要上车复核的传感器、时序与硬件接口。刷写只更新仿真席位，不连接实车、MCU 或裁判硬件。
- **一键试车**　按 [VS Code 指南](deploy/vscode/README.md)准备依赖，运行 **RM-Sim: One-Click Real→Sim & Live Tune (Watch)**。任务导入模型、编译并检查控制器、连接或启动本地房间。保存后自动重新构建并刷写，检查失败保留上一版。可在线调参并按席回滚。
- **通用机器人导入**　按 [CAD 标注规范](docs/cad-annotation-spec.md)描述底盘、轮组和安装位置，配合 STEP / STP、GLB 或 glTF 导入。控制器可用符合 [drive.h](profiles/control/drive.h) 的 C / C++ 源码或预编译 WASM。
- **队员共同调试**　通过房间准入检查后，每位成员均可调试，无需房主授权。同一服务的所有房间共享车型独占锁。另一位成员写入已锁车型时返回 `409 Conflict`，不同车型可同时调试。
- **多房间**　用 `--max-rooms` 设置容量（1 至 16，默认 **4**，含默认房）。各房间独立维护物理、席位和录像。满额再建房返回 `429 Too Many Requests`。详见[一键试车与多房实测](docs/workflow-verification.md)。

### 混编比赛与回放

- **三车型混编**　UL3 每队默认一台哨兵、一台过洞步兵和一台 [CAD 重装](docs/HEAVY_REPORT.md)。源文件 `底盘放大版-3.STEP` 的 SHA-256 为 `15bcecadf4f1da72b109514947a921fb3796ec3a5051980f4261f3d525336487`。 整车估算 22.825886 kg，可拆发射模块 1.862431 kg，四轮各 0.504070 kg。白色弹舱和桁架留车。红蓝 03 在出生位按 **H** 装拆。八轴机械臂通过 J6 四连杆闭环驱动腕部。夹爪以 `GRASP_PITCH = −10°` 抓住 p72，向车内抬升，保持模块水平。10.4 s 抓稳，13.7 s 提起，18.6 s 到槽口，19.8 s 锁紧，27.6 s 收臂。 **实体路径尚未通过。** 原始 STEP 网格显示腕部自碰撞。当前轨迹只供仿真和排查，不能下发实车。 见[质量修正、惯量、五类载荷与验证结果](docs/HEAVY_REPORT.md)。
- **[重装 VR 机械臂](docs/heavy-vr-arm-report.md)**　[桥接程序](tools/vr_heavy_bridge.py) 通过 WebSocket `vr_arm` 或 `POST /api/vr-arm` 接入[仿真控制器](arena/heavy_vr.py)。也可按 **L** 点动，按 **1** 到取放点，**Enter** 夹紧，**2** 到安装面，确认已对准后按 **Enter** 松爪，按 **0** 收臂，归位后按 **L** 退出。**I** 显示工作区。末端参考限速 0.40 m/s，丢失追踪后 150 ms 内停止。
- **[装头连接结合部受力分析与实车结构建议](docs/HEAVY_REPORT.md#装头连接结合部受力分析与实车结构建议)**　按 **M** 查看夹持载荷和锁紧后的轴向力、剪切力及弯矩。抓取力矩峰值 0.629 N·m，撞墙剪切峰值 289.833 N。实车需复核导轨间隙、抗剪与防脱。报告列出静载、装头、行驶碰撞、云台换向和发射的仿真结果。
- **[重装 42 mm 模块](docs/HEAVY_REPORT.md#42-mm-module-and-interlocks)**　锁紧后裁判自动确认装配。UL3 正赛开局 0 发、全队 200 金币，在补给区按 **J** 用 10 金币兑换 1 发。自由训练开局 200 发。按 **F** 或进入 **O** 操作手视角点左键发射。弹径 42.5 mm，质量 44.5 g，初速约 15.37 m/s，每发增加 100 热量，命中装甲基础伤害 200 HP。
- **[RMUL 2027 单局规则](docs/rmul-2027-rules.md)**　覆盖 UL3 控区、角色、补给、判罚和结算，以及 UL1 单挑。UL3 全队共享金币，可按角色购买额度。金币买活和战亡后仅靠底盘低速返航是仿真扩展。战亡或停用时装甲灯熄灭。
- **[Odin1 导航](docs/ODIN1_ZERO_CHEAT_REPORT.md)**　从空图开始，仅用本车观测。全分辨率射线并行计算，建图减少临时分配。物理目标为 500 Hz，雷达以 15 Hz 扫描。红方 01 哨兵的行为树负责出发、争夺控区和返航，见[对抗训练记录](docs/sentry-adversarial-report.md)。
- **[操作手视觉](docs/camera.md)**　每席的 `ArmorVisionSystem` 用标定相机的 RGB 图像识别装甲，卡尔曼跟踪不读取目标真值。HUD 显示检测、估计和预测。哨兵和过洞步兵均支持装甲辅瞄与 [UC 能量机关跟踪](docs/uc-rune.md)。
- **[多人训练室](docs/multiplayer-access.md)**　支持带密钥的局域网邀请、远程连接和延迟诊断。[部署目录](deploy/README.md) 提供 Ubuntu 服务、Mac 本地服务及浏览器连接配置。
- **[性能与 UE 评估](docs/perf-and-ue-evaluation.md)**　同机短测中混编手动驾驶从 258 Hz 提升至约 499 Hz。并发负载会影响持续吞吐量。报告包含[原始数据](docs/verification/perf/)和保留 Three.js 的依据。

![UL3 混编阵容](docs/screenshots/sentry/ul3-mixed-fleet.png)

## 项目文件分类导航表

| 模块 | 入口与职责 | 延伸阅读 |
|---|---|---|
| 实车与仿真边界 | [Real→Sim 与 Sim→Real 审计](docs/sim2real-audit.md)涵盖机械、控制、感知与上车复核 | [实施计划](docs/sim2real-workflow-plan.md) · [复验记录](docs/workflow-verification.md) |
| 一键试车与在线调试 | [VS Code 任务与启动配置](.vscode/)、[命令行](tools/rmsim_cli.py)、[一键启动与监听](tools/quickstart.py)、[按席刷写、调参与回滚](arena/flash.py) | [VS Code 指南](deploy/vscode/README.md) · [控制器接口](profiles/control/drive.h) |
| CAD 与控制器导入 | [模型转换](tools/import_cad_robot.py)、[模型包校验](arena/cad_package.py)、[自定义车辆装配](arena/custom_robot.py)、[控制器构建](tools/build_drive.py) | [标注规范](docs/cad-annotation-spec.md) · [标注示例](profiles/cad-import-example.json) |
| 多房间与团队协作 | [房间管理](arena/rooms.py)、[跨房间车型锁](arena/debug_lock.py)、[浏览器房间菜单](web/rooms.js) | [并发与锁测试](tests/test_workflow_v2.py) · [多房间性能测试](tools/benchmark_rooms.py) |
| 核心仿真与物理引擎 | [世界步进](arena/world.py)、[地形](arena/terrain.py)、[控区计分](arena/league.py)、[RMUL 裁判与金币](arena/rmul.py)、[房间与录像](arena/session.py)、[HTTP 与 WebSocket](server.py) | [比赛规则](docs/rules.md) |
| 哨兵底盘、云台、发射机构与自主决策 | [sentry.py](arena/sentry.py)、[sentry_gimbal.py](arena/sentry_gimbal.py)、[bt_engine.py](arena/bt_engine.py)、[sentry_bt.py](arena/sentry_bt.py)、[sentry_engage.py](arena/sentry_engage.py) | [自主决策](docs/sentry-autonomous-decision.md) · [验收报告](docs/SENTRY_REPORT.md) |
| Odin1 激光雷达与零作弊导航 | [lidar.py](arena/lidar.py)、[arena/nav_*.py](arena/) 负责观测、定位、建图与房间接入，[navigation.py](arena/navigation.py) 负责导航 | [传感器边界与路线测试](docs/odin1-sentry-nav.md) |
| 过洞步兵控制与裁判系统 | [cross.py](arena/cross.py)、[cross_motion.py](arena/cross_motion.py)、[cross_gimbal.py](arena/cross_gimbal.py)、[cross_shooter.py](arena/cross_shooter.py)、[cross_referee.py](arena/cross_referee.py)、[cross_native.py](arena/cross_native.py) | [底盘运动](docs/cross-motion.md) |
| 相机视觉与能量机关 | [装甲识别与跟踪](arena/armor_vision.py)、[相机标定](arena/camera_config.py)、[cross_vision.py](arena/cross_vision.py)、[rune.py](arena/rune.py)、[rune.js](web/rune.js)、[rune-view.js](web/rune-view.js) | [UC 能量机关](docs/uc-rune.md) · [相机](docs/camera.md) |
| Web 前端、3D 渲染、混编阵容与操作手 HUD | [web/](web/) 中的 [arena.js](web/arena.js)、[vehicles.js](web/vehicles.js)、[app.js](web/app.js)、[operator.js](web/operator.js)、[team-ui.js](web/team-ui.js) | [桌面指南](docs/desktop.md) |
| 服务器与客户端部署配置 | [deploy/server/](deploy/server/) 提供 systemd 服务与发布脚本，[deploy/client/](deploy/client/) 提供 macOS 启动器与 launchd 模板 | [部署和回滚](deploy/README.md) |
| 工程文档与自动化测试 | [docs/](docs/) 存放设计和验收记录，[tests/](tests/) 包含 Python、Node.js 及浏览器回归 | [复测](#复测) |

### 维护中的专题分支

三个分支都能独立运行完整的 V1.3。切换后先读根目录的 `BRANCH_README.md`，再按 `BRANCH_FILES.txt` 查找相关文件。

| 分支 | 维护范围 | 重点验证 |
|---|---|---|
| `infantry` | 哨兵、Odin1、行为树与 RMUL 补给 | 观测隔离、扫描一致性、对抗训练与返航 |
| `vision` | 标定 RGB、卡尔曼跟踪、操作手 HUD 与 UC 机关 | 零真值审计、分席显示、双面三档亮度 |
| `cross_tunnel` | 过洞步兵、伸缩姿态、原生运动库与固件建议 | 姿态压力、战亡熄灯、低速返航和视觉联动 |

**新克隆的资源**　[local-models/](local-models/) 按白名单跟踪 CrossTunnel 运行资源、原生库、重装的 `heavy.glb`、`heavy-model.json`、`heavy-budget.json`、`heavy-head-geometry.json`、`heavy-shooter.json` 以及哨兵的 `sentry.glb`、`sentry-model.json`、`sentry-budget.json` 和 `sentry-upper-geometry.json`。UL3 混编无需自行导出 CAD。UC 首次使用会从 GitHub 下载约 34 MiB 的参考几何并校验，缓存、原始 STEP、录像及测试输出留在本地。离线前可按[部署指南](deploy/README.md)预取。

## 快速开始

安装 [uv](https://docs.astral.sh/uv/getting-started/installation/) 后，在仓库根目录执行下列命令。首次启动需要联网安装 Python 3.12 和锁定依赖。

```sh
sh start.sh --field ul3 --profile mixed --open
```

1. 浏览器打开[本地训练室](http://127.0.0.1:8765/)。若 8765 已有服务，可在命令末尾加 `--port 8766`。第一位加入者默认坐入红方 01。
2. 按 **C** 查看驾驶席与导航选项。更换阵容会重开并释放席位。用 **WASD** 移动，**Q / E** 转向，空格制动。按 **O** 进入操作手界面。
3. 在 UC 场地按 **B** 打开或关闭机关观察窗。哨兵和过洞步兵驾驶席还可按 **U** 切换跟踪。
4. 多人开房可追加 `--lan`，仅向队员私发完整邀请链接。已有 `--lan-key-file` 的服务沿用原配置。远程接入和故障排查见[连接指南](docs/multiplayer-access.md)。

[第一代版本说明和实测数据](docs/generation-1.md) · [C++ 行走代码](docs/cross-motion.md) · [发射机构与判伤](docs/cross-shooter.md) · [云台](docs/cross-gimbal.md) · [质量来源](docs/mass-sources.md) · [底盘提取](docs/cad-extract.md)

## 项目说明

联想 Ubuntu 配套部署目录为 `~/rm-sim`。一份 MuJoCo 物理世界支持多名选手独立驾驶，浏览器通过局域网接收位置并用 WebGL 绘制三维画面。服务不连接机器人或裁判硬件。

[电脑端完整指南](docs/desktop.md) · [早期 0.4 验收结果](docs/verification/v04/README.md) · [比赛时钟和控区判定](docs/rules.md) · [相机](docs/camera.md) · [雷达](docs/lidar.md)

- **传感器** 传感器页支持两台车同时采集 Odin1 240 × 180 静态场地点云，UL3 标准样车和哨兵导航独立使用含移动车辆的实时局部点云，另有 Odin1 Lite、MID-360 配置。相机页可选 MV-CS060-10UC-PRO 实测内参和两套演示镜头，全部车型另有 [Hikvision 外部预设](docs/camera.md#hikvision-外部预设)，支持识别测试板与保存原尺寸单帧。控区页可将已判定的控制度记录与录像对照。
- **控制程序** 在标准样车上按 **K** 将底盘 JSON 或组合包应用到本席。可用[离线自检](docs/controller-check.md)验证 128 组按键及制动。[C 板](docs/cboard.md)和 [EtherCAT](docs/ethercat.md) 示例以本地虚拟反馈运行纯运动代码。
- **只读渲染流**　位于同一房间的 `/render`。未引入外部游戏代码或素材。过洞步兵已有 17 mm 发射机构与击打判伤，官方裁判系统仍未接入。

![操作手视角中的中央控制区争夺](docs/screenshots/v04-operator.png)

## 开始驾驶

- **联想 Ubuntu**　应用菜单搜索 **RM Sim 2027**，或者打开 [本机训练室](http://127.0.0.1:8765/)。应用菜单会启动用户级服务。退出登录或重启之后再次点开即可。关闭网页时仿真停止推进，服务保留在后台。
- **Mac 单客户端**　双击 `connect-mac.command`，它使用 SSH 别名（默认 `lenovo-ubuntu`，可设 `RM_SIM_SSH`）确认服务在运行，允许当前 Mac 的局域网地址访问，再打开训练室。切换 Wi-Fi 之后若 SSH 别名的 IP 已失效，需要先更新别名。服务不依赖 SSH 端口转发。
- **Windows x64**　解压完整发行包到可写位置，双击 `start.cmd`。发行包内带 uv，第一次需联网下载独立 Python 3.12 和锁定的依赖。保留终端窗口，退出用 Ctrl+C。Windows 未在目标电脑上启动验证，切换系统会停止 Ubuntu 服务。
- **其他安装**　安装 [uv](https://docs.astral.sh/uv/getting-started/installation/)，在项目目录执行 `sh start.sh --open`。首次运行自动建立独立环境。Mac、Linux 和 Windows 的环境目录互相隔离。UC 使用带校验的静态缓存，缓存缺失时第一次进入 UC 需要访问 GitHub。

第一名加入的操作手自动坐入红方 01。每位成员都能调试、重置和切换阵容。其余人从左上角选择空座，或选眼睛图标观战。保持浏览器前台焦点，选择英文键盘布局。

| 操作 | 功能 |
|---|---|
| W、S、A、D | 前后与横移，斜向自动归一化 |
| Q、E | 左转和右转 |
| Shift、空格 | 按住加速、制动 |
| V、鼠标拖动、滚轮 | 切换跟随、车载、全场，拖动观察，跟随视角调整距离。双击恢复默认 |
| O、Esc | 进入操作手视角、返回。U 在 RMUC 哨兵和过洞步兵驾驶席切换「视觉打符」，其他情况下开关队内状态图层 |
| N、J | [操作手视角](docs/screenshots/sentry/ul3-operator-armor-vision.png)中，N 开关装甲视觉。驾驶哨兵或过洞步兵时，J 切换辅瞄状态，两种车型共用仿真辅瞄。退出视角后 J 恢复补给兑换 |
| T、H | UL3 正赛中按提示购买额度或用队伍金币买活，桌面和操作手界面均可用 |
| H、M | 驾驶重装时，在装配区出生位按 H 装头或拆头，正赛按 J 换弹，M 查看四轮、关节、云台和初速。M 和 O 均显示装头、VR、限幅及 42 mm 模块状态。战亡后 H 按裁判提示买活 |
| L、I | 退出 O 后，L 切换机械臂点动，I 显示工作区。方向键和 PgUp / PgDn 移动，1、2 选择车头取放点和安装面，Enter 开合夹爪 |
| K | 哨兵、过洞步兵和重装打开刷写、调参与回滚，样车打开本席车辆和离线自检 |
| C、U、F | 选择驾驶席、切换队内状态图层、全屏 |
| G、F | 过洞步兵、哨兵和已装头重装供弹、发射。重装退出点动后可用方向键控制云台，在 O 中用鼠标瞄准、左键发射 |
| 方向键、Z、X | 过洞步兵：← → 转动云台 yaw，↑ ↓ 抬低头部，Z 缩头，X 伸头。伸头到位且无故障时才允许发射 |
| P、R | 暂停或继续、开始或停止录制 |
| 左上角场地菜单 | 切换场地、全场车型或自定义阵容。会重置全场并释放席位 |
| 回放 | 回看、拖动时间轴、下载 JSON。退出后恢复录制现场。每个场地和车型组合在 recordings 中保留最近一段，下一段会覆盖该组合的旧录像 |

**正赛计时**按 UL 3V3 五分钟、UL 1V1 两分钟、UC 七分钟倒数。过洞步兵、哨兵、重装和含这三类车任一车型的混编房间使用 [RMUL 2027 单局裁判](docs/rmul-2027-rules.md)。UL3 双方各有 600 控制度，计入控区与战亡扣分。驾驶席编号保持不变，HUD 另列竞赛角色及编号。场地菜单可预选下局步兵性能，补给区按 **J** 兑换一组允许发弹量。UL1 结算伤害回血和同血量判胜。混编时按席位分配角色，过洞步兵和标准样车按步兵结算。全场只有样车时仅练习时钟和控区。UC 保留原规则。

**自由训练**在左上角场地菜单选择，正向计时，不自动结束。UL 3V3 分别累加双方持有各区的总秒数。可开启荧光运动球碰撞实验，观察落地、车体推动和场地接触，在「传感器 → 控区」查看最近接触。切换计时模式会重置车辆位置和控区进度，保留席位和底盘配置。回到正赛计时自动移除运动球。自由训练单段录像满 7 分钟保存，训练继续。无驾驶席时物理暂停。

![相机标定板](docs/screenshots/desktop-vision.png)

## 第二个房间和维护

点击顶部房间名可新建、切换房间，查看房间数和调试锁。原链接进入 `default`，指定房间用 `/?room=design`，末尾可照常带 `#key=…`。同一服务默认最多 4 间，含默认房。每间房独立仿真，同一车型的调试锁由所有房间共享。见[一键试车与多房实测](docs/workflow-verification.md)。

新安装的用户服务默认只接受本机连接。已配置密钥的房间请按[多人连接指南](docs/multiplayer-access.md)验证身份。使用 `deploy/peer.sh` 后还允许一台指定的私网工作站。地址授权保存在用户的运行目录，退出该用户的所有会话后失效。只在可信网络使用。以下命令在联想的项目目录运行。

| 目的 | 命令 |
|---|---|
| 查看运行状态 | `systemctl --user status rm-sim` |
| 本机健康检查（无密钥） | `wget -qO- http://127.0.0.1:8765/api/status` |
| 查看日志 | `journalctl --user -u rm-sim -n 50` |
| 切回仅联想本机访问 | `sh deploy/peer.sh --local` |
| 停止本局服务 | `systemctl --user stop rm-sim` |
| 在另一个端口建立多人训练室 | `sh start.sh --lan --port 8766` |
| 独立单机启动 UC 重装场景 | `sh start.sh --field uc --profile heavy --port 8767 --open` |

多人训练室会在终端输出临时加入链接。若使用占位符，请把 `<LAN-IP>` 替换为联想电脑的局域网 IPv4 地址，保留末尾的房间密钥。仅向队员提供链接。该模式是局域网 HTTP，密钥用于准入，不加密传输。用 Ctrl+C 关闭临时房间。

## 车型与画面

- [样车配置](profiles/README.md) 使用 16.2 kg 标准演示参数。四个独立弹簧滑动关节，球形接触近似全向轮。JSON 可调整车身质量、悬挂刚度、阻尼、速度、加速度和轮端扭矩上限。可[一键导入](deploy/vscode/README.md)符合标注规范的四轮 CAD 与实现驱动接口的 C/C++、WASM 或组合包。
- [场地说明](fields/README.md) 包含来源、坐标和验收边界。UL 两张图由官方 CAD 转换，碰撞用分块近似。UL 3V3 可选地垫浮雕接触。UC 已用官方 STEP 抽查六个子件并修正两类坡面标高，使用第三方 2027 参考资产，去除额外封口和支架，能量机关在网页中旋转，物理碰撞模型仍保持初始姿态。软件渲染客户端会自动使用轻量 UC 画面，物理不变。
- 普通车载相机垂直视场角 65°。操作手相机使用海康标定内参和居中裁切，两者的样车安装俯角均为 8°。首版使用 Three.js 0.180.0 和 [本地依赖](web/vendor/LICENSE)。未接入 UE5。Mac 测试截图采用无独显的软件渲染，截图中的 FPS 不代表联想的显卡。
- 车载状态图层沿用现有 referee_task.c 的状态坐标和功率条布局。POWER 为样车驱动机械输出相对 80 W 的估算比例，标为 SIM。ESTOP 为 N/A。没有接入官方裁判系统。当前手感没有用实车日志校准。
- 过洞步兵另有一块发射机构面板，显示拨弹转速、摩擦轮转速、链速、出膛速度、热量与锁定状态，以及最近的命中记录。判伤按 2027 规则手册的固定伤害与有效检测速度实现，详见[发射机构与判伤](docs/cross-shooter.md)。同一面板的「云台」区块显示姿态、故障与三轴码值、目标码和力矩，详见[云台](docs/cross-gimbal.md)。
- 服务端物理步长 2 ms，浏览器对收到的房间状态独立插值。WASD、Q/E、Shift 对照底盘代码中的基础移动表达式，未移植整套固件。

## 复测

重装 v3 的 STEP 双构建、抓取实体和镜头检查通过。路径审计在六个停车样本中均检出七对腕部自碰撞。见[测试结果与环境限制](docs/HEAVY_REPORT.md#verification-results)。

在仓库根目录运行。首次执行 UC 测试前请预取参考几何，否则依赖它的用例会跳过。

```sh
export UV_PROJECT_ENVIRONMENT=".venv-$(uname -s)"
uv sync --locked --python 3.12
. "$UV_PROJECT_ENVIRONMENT/bin/activate"
python -B -m unittest tests/test_mixed_fleet.py tests/test_odin1_zero_cheat.py
python -B -c 'from tools.scene import reference; reference()'
```

安装 Node.js、Playwright 和 Chrome 后，在已激活的 Python 环境中运行 `python -m tools.check_live_ui`。脚本为完整 Node 测试创建临时回环房间，使用独立录像目录。可用 `NODE` 指定 Node 可执行文件。用 `python -m tools.perf_room --profiles mixed --modes manual auto` 复测物理频率。

下表按 Linux 路径列出，Mac 替换为 `.venv-Darwin/bin/python`。

| 目的 | 命令 |
|---|---|
| 单元与双客户端测试 | `.venv-Linux/bin/python -m unittest discover -s tests -v` |
| 运动与制动 | `.venv-Linux/bin/python -m tools.drive_check --output results/drive.json` |
| 三图悬挂样车负载 | `.venv-Linux/bin/python -m tools.load_test --seconds 60 --output results/load-60.json` |
| 独立空房间多人压测，会换图并重置房间 | `.venv-Linux/bin/python -m tools.room_check --dedicated-url http://127.0.0.1:8767 --output results/room.json` |
| 远程 SSH 下的 NVIDIA 离屏自检 | `MUJOCO_GL=egl sh check.sh --uc` |
| 原工程基础按键对比，仅供保有原源码和编译器的开发机 | `.venv-Darwin/bin/python -m tools.compare_input --output results/compare-input.json` |

[早期计划](docs/initial-plan.md) 保留作历史记录，当前支持范围以本文为准。

[旧版 0.2 联想实测](docs/verification/README.md) · [原始场地比对](fields/league-audit.json)
