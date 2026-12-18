# vision · 标定 RGB、操作手 HUD 与 UC 大能量机关

本分支保留 [V1.3（1.3.0）](README.md) 的服务端、Web 客户端和模型。[BRANCH_FILES.txt](BRANCH_FILES.txt) 列出了本专题的源码、资源、文档和回归测试，路径均相对仓库根目录。

## V1.3 一键试车与团队调试

重装 2、5 席已接入 [VR 机械臂](docs/heavy-vr-arm-report.md)和[双轴云台与 42 mm 模块](docs/HEAVY_REPORT.md#42-mm-module-and-interlocks)。按 L 点动、I 查看工作区、H 自动装拆。M 和 O 显示锁紧、限幅和裁判状态。未锁紧时禁止供弹和发射。仅橙色 p42 握把和黑色发射模块留在己方工作台上，白色弹舱和桁架固定在车上，出生位按 H 即可装头并同步裁判。自由训练有 200 发，UL3 正赛在补给区按 J 用 10 金币兑换 1 发，再按 F 或在操作手视角点左键。按 M 查看[装头连接结合部受力](docs/HEAVY_REPORT.md#装头连接结合部受力分析与实车结构建议)。参见[受力测试](tests/test_heavy_dock_loads.py)与[工作台及命中测试](tests/test_heavy_workbench.py)。参见[联锁测试](tests/test_heavy_42mm_launcher.py)与[遥操作测试](tests/test_heavy_vr_arm.py)。

UL3 默认混编支持直接刷写哨兵（席位 0、3）、过洞步兵（1、4）和 [CAD 重装](docs/HEAVY_REPORT.md)（2、5）。将 [heavy_ethercat.cpp](profiles/control/heavy_ethercat.cpp) 刷到席位 2，按 H 让机械臂装头，归位后再按 H 拆头。按 [8765 比赛房指南](deploy/vscode/README.md#直接刷写-8765-比赛房)启动监听。保存后浏览器自动加载新程序，按 K 调整八项参数或回滚最近 12 版，按 M 查看轮端遥测。详见[混编席位测试](tests/test_cross_sentry_live_flash.py)和[浏览器测试](tests/test_flash_ui.mjs)。

按 [CAD 标注规范](docs/cad-annotation-spec.md)核对相机安装位置，再逐席检查[相机配置](arena/camera_config.py)与[浏览器画面](web/camera.js)。用内置哨兵和过洞步兵复测 RGB 检测、遮挡和重获。刷写时会应用包内底盘参数，装甲跟踪器仍只接收本车图像观测。

- [Real→Sim 与 Sim→Real 审计](docs/sim2real-audit.md)列出可复用的代码、参数和需要上车复核的项目。[导入器](tools/import_cad_robot.py)处理带标注的模型，[车辆装配](arena/custom_robot.py)将模型接入仿真。
- 按 [VS Code 指南](deploy/vscode/README.md)运行 **RM-Sim: One-Click Real→Sim & Live Tune (Watch)**，或用 [CLI](tools/rmsim_cli.py) 的 `quickstart` 命令。保存后自动构建并检查，支持[按席刷写、调参与回滚](arena/flash.py)。仅更新仿真席位。
- 通过房间准入检查的成员均可调试。[车型锁](arena/debug_lock.py)跨房间独占，写入冲突返回 `409 Conflict`。[房间管理](arena/rooms.py)的 `--max-rooms` 默认 4 间，含默认房，超限返回 `429 Too Many Requests`。参阅[在线复验](docs/workflow-verification.md)。

## 先看哪条路径

| 场景 | 从仓库根目录启动 | 观察内容 |
|---|---|---|
| UL3 混编 | `sh start.sh --field ul3 --profile mixed --open` | 按 **O** 进入操作手视角，按 **N** 切换本席检测框与卡尔曼预测 |
| UC 混编 | `sh start.sh --field uc --profile mixed --open` | 红蓝双方的哨兵与过洞步兵均可切换机关跟踪 |
| UC 标准样车 | `sh start.sh --field uc --profile sample --open` | 按 **B** 查看观察窗、灯光和仿真时钟 |
| UC 过洞步兵 | `sh start.sh --field uc --profile cross --open` | 对照车载模拟相机、机关状态与客户端显示 |
| UL3 哨兵 | `sh start.sh --field ul3 --profile sentry --open` | 检查可见性、遮挡与决策遥测 |

首次运行需 [uv](https://docs.astral.sh/uv/getting-started/installation/) 和网络。默认地址为 <http://127.0.0.1:8765/>，换场景前用 Ctrl+C 关闭上一间房。UC 测试依赖本地参考几何，推荐先按下方命令预取。

## 代码与数据流

| 层次 | 入口与职责 |
|---|---|
| 相机参数与画面 | [catalog.json](profiles/camera/catalog.json) 与 [camera.js](web/camera.js) 保存相机配置，[arena.js](web/arena.js) 绘制场景，[operator.js](web/operator.js) 负责操作手视图。[相机说明](docs/camera.md) 记录内参与标定板范围 |
| UC 机关状态 | [rune.py](arena/rune.py) 维护机关时间与显示状态，[world.py](arena/world.py) 更新仿真帧。[terrain.py](arena/terrain.py) 和 [scene.py](tools/scene.py) 加载已校验的 UC 几何 |
| 装甲识别 | [相机标定](arena/camera_config.py) 和 [检测器配置](profiles/armor-detector.json) 供 [ArmorVisionSystem](arena/armor_vision.py) 使用。检测输入为本车 RGB 图像，卡尔曼滤波只接收观测结果。战亡熄灯和复活重获由[操作手测试](tests/test_operator_vision.py)验证 |
| 分席 HUD | [房间](arena/session.py) 按席位管理订阅和驾驶权限。[操作手界面](web/operator.js) 为四种车型显示检测、估计与预测。哨兵和过洞步兵驾驶员可用 **J** 切换本席装甲辅瞄，在 UC 用 **U** 切换机关跟踪 |
| UC 模拟感知 | [cross_vision.py](arena/cross_vision.py) 表达车载虚拟相机观测和视觉状态，使用仿真场景信息。与浏览器标定板的图像检测分开测试 |
| 下层接口 | [cross_gimbal.py](arena/cross_gimbal.py) 定义姿态控制和绝对目标接口。[cross.py](arena/cross.py) 负责仿真车辆集成。接口对应关系见 [UC 说明](docs/uc-rune.md) |
| 客户端同步 | [session.py](arena/session.py) 处理席位状态，[server.py](server.py) 提供 `/ws` 和 `/api/status`。[app.js](web/app.js) 接收帧，[rune.js](web/rune.js) 更新三维旋转与灯光，[rune-view.js](web/rune-view.js) 和 [rune.css](web/rune.css) 管理观察窗 |
| 哨兵视线 | [sentry_engage.py](arena/sentry_engage.py) 使用标定 RGB 检测与跟踪结果，[nav_session.py](arena/nav_session.py) 和 [sentry_bt.py](arena/sentry_bt.py) 负责决策接入。视线判定不属于 Odin1 定位输入，详见[自主决策](docs/sentry-autonomous-decision.md) |

## 复测

从仓库根目录执行。缺少 UC 缓存时，部分用例会跳过。下面的预取命令会下载并校验固定版本的参考资源。

```sh
export UV_PROJECT_ENVIRONMENT=".venv-$(uname -s)"
uv sync --locked --python 3.12
. "$UV_PROJECT_ENVIRONMENT/bin/activate"

# V1.3 调试锁、房间隔离与容量
python -m unittest tests.test_workflow_v2
python -B -c 'from tools.scene import reference; reference()'
python -m unittest -v tests.test_armor_vision tests.test_armor_vision_zero_cheat tests.test_camera_config
python -m unittest -v tests.test_operator_vision tests.test_universal_aim_and_rune
# 需 Node.js、Playwright 和 Chrome，含分席 HUD 与混编 UC 的现场测试
python -m tools.check_live_ui
python -B -m unittest -v tests.test_cross_rune_vision tests.test_rune tests.test_sentry_autonomous_combat
python -B -m unittest -v tests.test_camera tests.test_depth tests.test_cross_gimbal
```

- [交互机关](tests/test_cross_rune_vision.py) 检查动态状态、房间消息与帧数据。[观察窗](tests/test_rune.py) 检查灯序、暂停、重开、录像以及 HTTP 和 WebSocket 的一致性。
- [哨兵感知](tests/test_sentry_autonomous_combat.py) 检查遮挡和补给驻留时的行为。[相机参数](tests/test_camera.py) 检查前端与配置文件的一致性。
- [机关浏览器回归](tests/test_rune_browser.py) 与 [标定板浏览器回归](tests/test_camera_browser.py) 是独立入口。前者自建临时房间，逐一检查三份模型的正反两面及暗、亮、激活三档亮度，后者离线加载页面。可用下列命令运行，Playwright 仅用于测试。

```sh
uv run --locked --with playwright python -m playwright install chromium
uv run --locked --with playwright python -B -m tests.test_rune_browser
uv run --locked --with playwright python -B -m tests.test_camera_browser
```

已有 Google Chrome 时可直接执行 `uv run --locked --with playwright python -B -m tests.test_rune_browser --channel chrome`。
