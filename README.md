# RM Sim 2027 · V1.1

**NYUSH Robotics Club** · [快速开始](#快速开始) · [部署和回滚](deploy/README.md) · [队员连接指南](deploy/client/README.md) · [第一代历史版本](docs/generation-1.md)

## V1.1 版本说明

Git 标签 `v1.1`，应用版本 `1.1.0`。在仓库根目录执行 `sh start.sh --field ul3 --profile mixed --open` 即可进入混编训练室。仿真运行在 MuJoCo 中，浏览器负责交互和绘制，不连接实车。

- **三车型混编**　每队依次为哨兵、过洞步兵、重载样车。可以按席位替换车型，红蓝双方可独立编排。录像按完整阵容区分，继续支持读取 0.5.0 录像。
- **哨兵与导航**　加入哨兵 CAD、底盘、云台和发射机构仿真。UL3 红方 01 支持行为树决策与补给区恢复。Odin1 导航从空图开始，只读本车观测。裁判和视线判定独立于导航。
- **过洞步兵与视觉**　修复伸缩姿态边界和连续切换问题。UC 场地支持过洞步兵模拟相机与大能量机关交互，标准和重载样车可打开观察窗。
- **部署**　提供 Ubuntu 用户服务、Mac 本地服务和远程浏览器连接指南。服务配置和录像保存在版本目录外。

![UL3 混编阵容](docs/screenshots/sentry/ul3-mixed-fleet.png)

## 项目文件分类导航表

| 模块 | 入口与职责 | 延伸阅读 |
|---|---|---|
| 核心仿真与物理引擎 | [世界步进](arena/world.py)、[地形](arena/terrain.py)、[比赛计分](arena/league.py)、[房间与录像](arena/session.py)、[HTTP 与 WebSocket](server.py) | [比赛规则](docs/rules.md) |
| 哨兵底盘、云台、发射机构与自主决策 | [sentry.py](arena/sentry.py)、[sentry_gimbal.py](arena/sentry_gimbal.py)、[bt_engine.py](arena/bt_engine.py)、[sentry_bt.py](arena/sentry_bt.py)、[sentry_engage.py](arena/sentry_engage.py) | [自主决策](docs/sentry-autonomous-decision.md) · [验收报告](docs/SENTRY_REPORT.md) |
| Odin1 激光雷达与零作弊导航 | [lidar.py](arena/lidar.py)、[arena/nav_*.py](arena/) 负责观测、定位、建图与房间接入，[navigation.py](arena/navigation.py) 负责导航 | [传感器边界与路线测试](docs/odin1-sentry-nav.md) |
| 过洞步兵控制与裁判系统 | [cross.py](arena/cross.py)、[cross_motion.py](arena/cross_motion.py)、[cross_gimbal.py](arena/cross_gimbal.py)、[cross_shooter.py](arena/cross_shooter.py)、[cross_referee.py](arena/cross_referee.py)、[cross_native.py](arena/cross_native.py) | [底盘运动](docs/cross-motion.md) |
| 相机视觉与能量机关 | [cross_vision.py](arena/cross_vision.py)、[rune.py](arena/rune.py)、[rune.js](web/rune.js)、[rune-view.js](web/rune-view.js) | [UC 能量机关](docs/uc-rune.md) · [相机](docs/camera.md) |
| Web 前端、3D 渲染、混编阵容与操作手 HUD | [web/](web/) 中的 [arena.js](web/arena.js)、[vehicles.js](web/vehicles.js)、[app.js](web/app.js)、[operator.js](web/operator.js) | [桌面指南](docs/desktop.md) |
| 服务器与客户端部署配置 | [deploy/server/](deploy/server/) 提供 systemd 服务与发布脚本，[deploy/client/](deploy/client/) 提供 macOS 启动器与 launchd 模板 | [部署和回滚](deploy/README.md) |
| 工程文档与自动化测试 | [docs/](docs/) 存放设计和验收记录，[tests/](tests/) 包含 Python、Node.js 及浏览器回归 | [复测](#复测) |

三个专题分支均从同一版本创建，保留完整运行环境。切换到 `infantry`（哨兵与导航）、`vision`（视觉）或 `cross_tunnel`（过洞步兵）后，先读根目录的 `BRANCH_README.md`。

**新克隆的资源**　[local-models/](local-models/) 按白名单跟踪 CrossTunnel 运行资源、原生库以及哨兵的 `sentry.glb`、`sentry-model.json`、`sentry-budget.json` 和 `sentry-upper-geometry.json`。UL3 混编无需自行导出 CAD。UC 首次使用会从 GitHub 下载约 34 MiB 的参考几何并校验，缓存、原始 STEP、录像及测试输出留在本地。离线前可按[部署指南](deploy/README.md)预取。

## 快速开始

运行 `sh start.sh --field ul3 --profile mixed` 进入[混编战队](docs/screenshots/sentry/ul3-mixed-fleet.png)。红蓝双方的 01、02、03 号车依次为哨兵、过洞步兵、重载样车。房主可在左上角场地菜单更改车位，取消「双方同阵容」可分别设置红蓝两队。点击「应用阵容」会重新开局并释放驾驶席。点击「混编战队」可恢复默认阵容，也可切换到任一单一车型。

按 **C** 查看各席车型和驾驶状态。按 **M** 查看当前哨兵或过洞步兵的轮端遥测，驾驶标准或重载样车时打开本席车辆导入窗口。混编录像按场地和完整阵容分别保存。详见[哨兵模型与验收报告](docs/SENTRY_REPORT.md)。

- **[UL3 地面导航](docs/odin1-sentry-nav.md)**　哨兵和标准样车红方 01 用单台 Odin1、轮速和陀螺从空图开始定位建图。按 **C** 选择巡航、中央驻留或返回补给。哨兵另有[自主决策 (BT)](docs/sentry-autonomous-decision.md)，标准样车默认「全自主决策」。空格制动，手动驾驶即退出导航。
- **[UC 能量机关观察窗](docs/uc-rune.md)**　所有车型都可在 RMUC 2027 点击「风车」或按 **B** 查看旋转与灯光，再按 **B** 恢复原视角。驾驶哨兵或过洞步兵时，按 **U** 切换「视觉打符」。哨兵目前仅记录开关状态。

安装 [uv](https://docs.astral.sh/uv/getting-started/installation/) 后，在仓库根目录运行 `sh start.sh`。Windows 可双击 `start.cmd`。首次运行需要下载 Python 3.12 和锁定的依赖。浏览器进入 [本地训练室](http://127.0.0.1:8765/)。默认进入 UL 3V3，房主自动坐入红方 01。

- **驾驶**　WASD 平移，Q / E 转向，Shift 全速，空格制动。M 查看四个行走电机，O 进入操作手视角。过洞步兵另加 G 供弹、F 发射，方向键转动云台、Z 缩头、X 伸头。
- **联机**　在可信局域网运行 `sh start.sh --lan`，通过终端生成的带密钥链接加入。已有联想用户服务时，可在 Mac 双击 `connect-pair-mac.command`。
- **车型**　过洞步兵使用从 STEP 提取的底盘与四路独立轮端反馈。车顶观察舱已按模型包移除，改为按原车 CAD 渲染。发射机构、装甲模块与击打判伤已实现，见[发射机构与判伤](docs/cross-shooter.md)；云台三轴电机、伸缩姿态与操作见[云台](docs/cross-gimbal.md)。标准或重载样车席位可以单独导入 JSON。

[第一代版本说明和实测数据](docs/generation-1.md) · [C++ 行走代码](docs/cross-motion.md) · [发射机构与判伤](docs/cross-shooter.md) · [云台](docs/cross-gimbal.md) · [质量来源](docs/mass-sources.md) · [底盘提取](docs/cad-extract.md)

## 项目说明

联想 Ubuntu 配套部署目录为 `~/rm-sim`。一份 MuJoCo 物理世界支持多名选手独立驾驶，浏览器通过局域网接收位置并用 WebGL 绘制三维画面。服务不连接机器人或裁判硬件。

[电脑端完整指南](docs/desktop.md) · [早期 0.4 验收结果](docs/verification/v04/README.md) · [比赛时钟和控区判定](docs/rules.md) · [相机](docs/camera.md) · [雷达](docs/lidar.md)

- **传感器** 传感器页支持两台车同时采集 Odin1 240 × 180 静态场地点云，UL3 标准样车和哨兵导航独立使用含移动车辆的实时局部点云，另有 Odin1 Lite、MID-360 配置。相机页可选 MV-CS060-10UC-PRO 实测内参和两套演示镜头，全部车型另有 [Hikvision 外部预设](docs/camera.md#hikvision-外部预设)，支持识别测试板与保存原尺寸单帧。控区页可将已判定的控制度记录与录像对照。
- **控制程序** 在标准或重载样车上按 **K** 将底盘 JSON 或组合包应用到本席。可用[离线自检](docs/controller-check.md)验证 128 组按键及制动。[C 板](docs/cboard.md)和 [EtherCAT](docs/ethercat.md) 示例以本地虚拟反馈运行纯运动代码。
- **只读渲染流**　位于同一房间的 `/render`。未引入外部游戏代码或素材。过洞步兵已有 17 mm 发射机构与击打判伤，官方裁判系统仍未接入。

![操作手视角中的中央控制区争夺](docs/screenshots/v04-operator.png)

## 开始驾驶

- **联想 Ubuntu**　应用菜单搜索 **RM Sim 2027**，或者打开 [本机训练室](http://127.0.0.1:8765/)。应用菜单会启动用户级服务。退出登录或重启之后再次点开即可。关闭网页时仿真停止推进，服务保留在后台。
- **Mac 单客户端**　双击 `connect-mac.command`，它使用 SSH 别名（默认 `lenovo-ubuntu`，可设 `RM_SIM_SSH`）确认服务在运行，允许当前 Mac 的局域网地址访问，再打开训练室。切换 Wi-Fi 之后若 SSH 别名的 IP 已失效，需要先更新别名。服务不依赖 SSH 端口转发。
- **Windows x64**　解压完整发行包到可写位置，双击 `start.cmd`。发行包内带 uv，第一次需联网下载独立 Python 3.12 和锁定的依赖。保留终端窗口，退出用 Ctrl+C。Windows 未在目标电脑上启动验证，切换系统会停止 Ubuntu 服务。
- **其他安装**　安装 [uv](https://docs.astral.sh/uv/getting-started/installation/)，在项目目录执行 `sh start.sh --open`。首次运行自动建立独立环境。Mac、Linux 和 Windows 的环境目录互相隔离。UC 使用带校验的静态缓存，缓存缺失时第一次进入 UC 需要访问 GitHub。

第一名加入的操作手拥有房主权限，自动坐入红方 01。其余人从左上角选择空座，或选眼睛图标观战。保持浏览器前台焦点，选择英文键盘布局。

| 操作 | 功能 |
|---|---|
| W、S、A、D | 前后与横移，斜向自动归一化 |
| Q、E | 左转和右转 |
| Shift、空格 | 按住加速、制动 |
| V、鼠标拖动、滚轮 | 切换跟随、车载、全场，拖动观察，跟随视角调整距离。双击恢复默认 |
| O、Esc | 进入操作手视角、返回。U 在 RMUC 云台驾驶席切换「视觉打符」，其他情况下开关队内状态图层 |
| N、J | [操作手视角](docs/screenshots/sentry/ul3-operator-armor-vision.png)中，N 开关装甲视觉。驾驶哨兵或过洞步兵时，J 切换辅瞄状态，暂不控制云台。退出视角后 J 恢复补给兑换 |
| K | 在普通驾驶视角打开本席车辆，选择示例、导入组合包或离线自检 |
| C、U、F | 选择驾驶席、切换队内状态图层、全屏 |
| G、F | 过洞步兵：供弹、发射。驾驶视角下 F 发射，非驾驶视角下 F 全屏 |
| 方向键、Z、X | 过洞步兵：← → 转动云台 yaw，↑ ↓ 抬低头部，Z 缩头，X 伸头。伸头到位且无故障时才允许发射 |
| P、R | 房主暂停或继续、开始或停止录制 |
| 左上角场地菜单 | 切换场地、全场车型或自定义阵容。会重置全场并释放席位 |
| 回放 | 回看、拖动时间轴、下载 JSON。退出后恢复录制现场。每个场地和车型组合在 recordings 中保留最近一段，下一段会覆盖该组合的旧录像 |

**正赛计时**按 UL 3V3 五分钟、UL 1V1 两分钟、UC 七分钟倒数。过洞步兵、哨兵和含这两类车任一车型的混编房间使用 [RMUL 2027 单局裁判](docs/rmul-2027-rules.md)。UL3 双方各有 600 控制度，计入控区与战亡扣分。驾驶席编号保持不变，HUD 另列竞赛角色及编号。场地菜单可预选下局步兵性能，补给区按 **J** 兑换一组允许发弹量。UL1 结算伤害回血和同血量判胜。混编时按席位分配角色，过洞步兵和标准样车按步兵结算，重载样车按重装结算。全场只有样车时仅练习时钟和控区。UC 保留原规则。

**自由训练**在左上角场地菜单选择，正向计时，不自动结束。UL 3V3 分别累加双方持有各区的总秒数。可开启荧光运动球碰撞实验，观察落地、车体推动和场地接触，在「传感器 → 控区」查看最近接触。切换计时模式会重置车辆位置和控区进度，保留席位和底盘配置。回到正赛计时自动移除运动球。自由训练单段录像满 7 分钟保存，训练继续。无驾驶席时物理暂停。

![相机标定板](docs/screenshots/desktop-vision.png)

## 第二个房间和维护

当前用户服务默认只接受本机连接。使用 `deploy/peer.sh` 后还允许一台指定的私网工作站。地址授权保存在用户的运行目录，退出该用户的所有会话后失效。只在可信网络使用。以下命令在联想的项目目录运行。

| 目的 | 命令 |
|---|---|
| 查看运行状态 | `systemctl --user status rm-sim` |
| 本机健康检查 | `wget -qO- http://127.0.0.1:8765/api/status` |
| 查看日志 | `journalctl --user -u rm-sim -n 50` |
| 切回仅联想本机访问 | `sh deploy/peer.sh --local` |
| 停止本局服务 | `systemctl --user stop rm-sim` |
| 在另一个端口建立多人训练室 | `sh start.sh --lan --port 8766` |
| 独立单机启动 UC 重载场景 | `sh start.sh --field uc --profile heavy --port 8767 --open` |

多人训练室会在终端输出临时加入链接。若使用占位符，请把 `<LAN-IP>` 替换为联想电脑的局域网 IPv4 地址，保留末尾的房间密钥。仅向队员提供链接。该模式是局域网 HTTP，密钥用于准入，不加密传输。用 Ctrl+C 关闭临时房间。

## 车型与画面

- [样车配置](profiles/README.md) 使用 16.2 kg 和 24.2 kg 两套演示参数。四个独立弹簧滑动关节，球形接触近似全向轮。JSON 可调整车身质量、悬挂刚度、阻尼、速度、加速度和轮端扭矩上限。标准与重载样车共享外形，尚未实现任意 CAD 或固件的自动导入。
- [场地说明](fields/README.md) 包含来源、坐标和验收边界。UL 两张图由官方 CAD 转换，碰撞用分块近似。UL 3V3 可选地垫浮雕接触。UC 已用官方 STEP 抽查六个子件并修正两类坡面标高，使用第三方 2027 参考资产，去除额外封口和支架，能量机关在网页中旋转，物理碰撞模型仍保持初始姿态。软件渲染客户端会自动使用轻量 UC 画面，物理不变。
- 普通车载相机垂直视场角 65°。操作手相机使用海康标定内参和居中裁切，两者的样车安装俯角均为 8°。首版使用 Three.js 0.180.0 和 [本地依赖](web/vendor/LICENSE)。未接入 UE5。Mac 测试截图采用无独显的软件渲染，截图中的 FPS 不代表联想的显卡。
- 车载状态图层沿用现有 referee_task.c 的状态坐标和功率条布局。POWER 为样车驱动机械输出相对 80 W 的估算比例，标为 SIM。ESTOP 为 N/A。没有接入官方裁判系统。当前手感没有用实车日志校准。
- 过洞步兵另有一块发射机构面板，显示拨弹转速、摩擦轮转速、链速、出膛速度、热量与锁定状态，以及最近的命中记录。判伤按 2027 规则手册的固定伤害与有效检测速度实现，详见[发射机构与判伤](docs/cross-shooter.md)。同一面板的「云台」区块显示姿态、故障与三轴码值、目标码和力矩，详见[云台](docs/cross-gimbal.md)。
- 服务端物理步长 2 ms，客户端每秒约接收 30 帧状态，浏览器独立插值。WASD、Q/E、Shift 对照底盘代码中的基础移动表达式，未移植整套固件。

## 复测

在仓库根目录运行。首次执行 UC 测试前请预取参考几何，否则依赖它的用例会跳过。

```sh
export UV_PROJECT_ENVIRONMENT=".venv-$(uname -s)"
uv sync --locked --python 3.12
. "$UV_PROJECT_ENVIRONMENT/bin/activate"
python -B -m unittest tests/test_mixed_fleet.py tests/test_odin1_zero_cheat.py
python -B -c 'from tools.scene import reference; reference()'
```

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
