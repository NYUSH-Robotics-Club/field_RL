# infantry · 哨兵、行为树与 Odin1 导航

本分支保留 [V1.1](README.md) 完整仿真。查找具体文件可打开 [BRANCH_FILES.txt](BRANCH_FILES.txt)，每行一个相对仓库根目录的路径。首次阅读建议从房间驱动 [nav_session.py](arena/nav_session.py) 开始，分别跟进观测、决策和车辆状态。

## 启动并观察

在仓库根目录安装 [uv](https://docs.astral.sh/uv/getting-started/installation/) 后执行下列命令。浏览器进入 UL3，按 **C** 查看红方 01 并选择「自主决策 (BT)」。手动驾驶会交还控制权。若需检查混编席位，把 `sentry` 换为 `mixed`。用 Ctrl+C 停服。

```sh
sh start.sh --field ul3 --profile sentry --open
```

## 代码索引

| 关注点 | 文件与分工 |
|---|---|
| 房间和物理步进 | [server.py](server.py) 接收 WebSocket 消息，[session.py](arena/session.py) 管理席位与回放，[world.py](arena/world.py) 推进物理并同步裁判状态 |
| 观测边界 | [lidar.py](arena/lidar.py)、[Odin1 配置](profiles/lidar/odin1.json)、[nav_adapter.py](arena/nav_adapter.py)、[nav_packet.py](arena/nav_packet.py) 构成单雷达、轮端反馈和陀螺观测入口 |
| 定位与规划 | [nav_localization.py](arena/nav_localization.py) 估计位姿，[nav_grid.py](arena/nav_grid.py) 维护高程栅格与路径，[nav_motion.py](arena/nav_motion.py) 记录短时移动点簇，[navigation.py](arena/navigation.py) 生成导航指令 |
| 决策与接管 | [nav_session.py](arena/nav_session.py) 管理每局观测与驾驶权。[bt_engine.py](arena/bt_engine.py) 定义行为树节点，[sentry_bt.py](arena/sentry_bt.py) 实现黑板、任务切换和补给决策，[sentry_engage.py](arena/sentry_engage.py) 负责仿真视线与遮挡 |
| 补给区裁判 | [world.py](arena/world.py) 的 `_update_supply` 提交车体位置，[cross_referee.py](arena/cross_referee.py) 的 `update_zones` 判定己方区域、受击暂停和恢复。行为树读取 `in_supply_zone`、`healing`，由裁判更新生命值。[league.py](arena/league.py) 独立处理控区计分 |
| 车辆与模型 | [sentry.py](arena/sentry.py) 组装混合驱动底盘和发射机构仿真，[sentry_gimbal.py](arena/sentry_gimbal.py) 维护云台状态。[cross.py](arena/cross.py) 提供共用物理逻辑。模型和预算在 [local-models/](local-models/)，生成与预览见 [build_sentry.py](tools/build_sentry.py)、[preview_sentry.py](tools/preview_sentry.py) |
| 浏览器 | [navigation.js](web/navigation.js) 展示模式和遥测，[vehicles.js](web/vehicles.js) 解析席位，[arena.js](web/arena.js) 渲染模型，[operator.js](web/operator.js) 绘制 HUD，[app.js](web/app.js) 绑定输入 |

**零作弊范围**　导航核心从空图开始，只能消费观测包。裁判和视线模块能访问仿真场景，其世界坐标不能回流到定位或规划。排查时分别阅读[导航设计](docs/odin1-sentry-nav.md)、[隔离审计](docs/ODIN1_ZERO_CHEAT_REPORT.md)、[自主决策](docs/sentry-autonomous-decision.md)和[哨兵验收报告](docs/SENTRY_REPORT.md)。

## 复现出生点与中央区对抗

[评估器](tools/train_sentry_adversarial.py) 使用混编 UL3 房间，从第一个物理步启用红 01 自主导航。运行 `python -m tools.train_sentry_adversarial --jobs 4` 可逐场输出 JSON，追加 `--sweep` 可比较参数。场景覆盖平地和浮雕出发、双车争点、撤退补给和多种蓝方路线。参阅[基线与对抗结果](docs/sentry-adversarial-report.md)和[回归用例](tests/test_sentry_adversarial.py)。

## 从仓库根目录复测

```sh
export UV_PROJECT_ENVIRONMENT=".venv-$(uname -s)"
uv sync --locked --python 3.12
. "$UV_PROJECT_ENVIRONMENT/bin/activate"

# 快速检查隔离边界、混编和补给决策
python -B -m unittest -v tests.test_odin1_zero_cheat tests.test_mixed_fleet tests.test_sentry_bt

# 模型、底盘、上装、导航、视线、房间和长轨迹
python -B -m unittest discover -s tests -p 'test_sentry_*.py' -v
python -B -m unittest discover -s tests -p 'test_odin1_*.py' -v
python -B -m unittest -v tests.test_lidar tests.test_depth tests.test_league tests.test_session
python -B -m unittest -v tests.verify_odin1

# Node.js 22.15+，默认跳过需要独立房间的浏览器用例
node --test tests/test_sentry_ui.mjs tests/test_odin1_ui.mjs tests/test_mixed_fleet_ui.mjs
```

[轨迹测试](tests/test_odin1_trajectory.py) 和 [整局验证](tests/verify_odin1.py) 耗时较长。需要实时浏览器检查时另装 Node Playwright 和 Chrome，在独立终端启动无人占用的哨兵房，再运行 `CHROME_CHANNEL=chrome SENTRY_SOFTWARE=1 SENTRY_URL=http://127.0.0.1:8765 node --test tests/test_sentry_ui.mjs`。该测试会重置房间。
