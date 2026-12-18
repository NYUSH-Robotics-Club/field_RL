# 从实车资产到在线调试的复验

2026-12-18，基线 `2474fd2`，分支 `crd/sim2real-workflow`。所有动态验证使用临时回环端口，未连接两台机器的在线训练服务。

| 核对项 | 结果 |
|---|---|
| 一次操作能否完成导入、启动、试车、保存生效 | **能**。在配置好的工作区执行一次 VS Code 任务，实测加载哨兵 CAD、编译 C++、试车和热更新。需要符合标注规范及驱动接口的输入。 |
| 第二位成员能否调试，模型和房间是否隔离 | **能**。同一服务所有房间共享车型锁，同车型冲突实测 409。默认房计入 4 间上限，第 5 间实测 429。 |
| 是否需要买硬件 | **这条仿真链路无需新增硬件**。M2 Pro 上四间 UL3 同时驾驶复测达到实时。高负载首测只有两间稳定实时。未测联想本轮四房性能。 |

## 1. 一键试车和真实保存

基线的 [CLI](../tools/rmsim_cli.py) 分别提供构建、检查、刷写和监听，[导入器](../tools/import_cad_robot.py) 单独落盘。[任务列表](../.vscode/tasks.json) 没有串起首次 CAD 导入和房间启动。现在先按 [VS Code 指南](../deploy/vscode/README.md) 配置软件，再运行 **RM-Sim: One-Click Real→Sim & Live Tune (Watch)**。任务没有参数弹窗。等效的一条命令如下，18765 请换成自己空闲的端口，避免连到已有 SSH 隧道。

```sh
python tools/rmsim_cli.py quickstart profiles/control/comfort.cpp --cad local-models/sentry.glb --manifest profiles/cad-import-example.json --id sentry-live --url http://127.0.0.1:18765 --auto-start --watch --open
```

1. 先在本地转换并检查 CAD，按 [drive.h](../profiles/control/drive.h) 编译控制程序并自检。支持 C、C++、WASM、`.rmcar.json` 和底盘 JSON。无 CAD 时可单独提供源码或搭配 `--vehicle profiles/import-example.json`。有 CAD 时机械参数写入[旁注](cad-annotation-spec.md)。
2. 仅当本机 HTTP 端口拒绝连接时，`--auto-start` 才启动回环服务。已有服务直接连接。取得目标车型锁后，服务端再次检查并发布席位版本。C++ 示例两端均通过 128 组检查。浏览器加载 WASM，在驾驶席按键试车。
3. 监听源码、头文件、CAD、旁注与选定的底盘文件。编译或校验失败保留上一版。只改控制器就复用几何，改几何时生成带散列的新 ID，换车重开一局并保留席位。重新启动任务应指定新版或未用的 ID。机械师可在同一开发机运行 **Live Mechanical Tune**，填监听器输出的 `lock.debugger_id`，把需保留的调整同步回源配置，避免被下次刷写覆盖。
4. Ctrl+C 或 VS Code **终止任务**释放本次监听新取得的锁，自动启动的房间保留供试车。首次输出含 `server_pid`。仅需刷写一次时省略 `--watch`。

**实测记录**　[VS Code 和 Chrome 的散列与采样](verification/workflow-v2/editor-and-chrome.json)来自两次独立运行。

- VS Code 1.124.2 在隔离的临时工作区中执行一次该任务，仅替换端口为 61863 并隔离测试目录和环境。实际保存 `comfort.cpp` 副本，将 `.7f` 改为 `.35f`。同一 `custom:sentry-live` 从 r1 升到 r2，簧上质量均为 14.81154 kg。首次发现终止任务发送 SIGHUP 导致锁未释放，修复后重跑，终止 2 秒后锁数为 0。此轮用测试处理器记录 `--open` 请求的 URL，未接管用户的默认浏览器。
- [Chrome 实车资产测试](../tests/test_flash_ui.mjs)在一个页面、一条 WebSocket 上连续试车，真实 Worker 运行编译产物。按 Shift+W，前进指令达到目标后约 0.20 至 0.45 仿真秒取服务器速度均值，每次试车后制动。两次运行生成的 WASM 散列逐版一致。

| 版本和输入 | WASM SHA-256 前缀 | 归一化前进指令 | 车速均值 m/s | 帧数 |
|---|---|---:|---:|---:|
| r1 标准样车 + comfort.cpp | bb71da44ad78 | 0.777778 | 0.6673 | 16 |
| r2 哨兵 GLB + 旁注 + 相同源码 | bb71da44ad78 | 0.777778 | 0.6911 | 16 |
| r3 相同 CAD，保存修改后的源码 | 1b320121bde1 | 0.388889 | 0.3468 | 17 |

哨兵示例四轮接地高度误差均为 0，车身离地 25.430 mm。保守的轮组与车身包围盒有重叠警告，仍需在 CAD 内检查悬挂扫掠间隙。以上数据验证仿真响应，不能据此认定实车安全或动力学精度。

**STEP 交叉验证**　用 [OCP 装配测试](../tests/test_cad_import_pipeline.py)生成命名为 CHASSIS 和四个 WHEEL 的 `test.stp`，将默认密度设为 1000 kg/m³。执行 `quickstart profiles/control/comfort.cpp --cad test.stp --manifest robot.manifest.json --url http://127.0.0.1:62227 --room step-lab --auto-start --debugger tester`，1.862 秒内完成转换、双端自检、启动、建房、加锁和刷写。Chrome 加载 GLB 和控制器均返回 200，按 Shift+W 1.5 秒峰值 0.7127 m/s。该几何测试件也触发包围盒重叠提示，详见[验证报告和浏览器采样](verification/workflow-v2/step-and-chrome.json)。

## 2. 谁能调试、谁持有锁、还能开几间房

**成员权限**　房间继续检查密钥、来源、Host、peer 和输入格式。未带必需密钥或跨来源请求实测 403。第二个浏览器可调参、刷写、回滚、重置、暂停、选座和切换阵容。顶部房间菜单可建房、加入、查看容量和释放自己的锁。第一位连接者仍默认坐红方 01。驾驶输入、导航托管和裁判购买沿用各自的比赛规则。

**调试锁**　每个内置 `profile:<名称>` 或 `custom:<id>` 在一个服务进程中只有一个持有者。刷写、调参、回滚及旧版 WebSocket 底盘写入都受检查。跨车型回滚同时保护当前和恢复目标。已注册的 CAD 几何不可用同名上传覆盖。普通选座、切换阵容不改写共享模型。

- `GET /api/debug-lock/status` 或状态广播 `debugLocks` 显示持有者和剩余秒数。`POST /api/debug-lock/acquire`、`POST /api/debug-lock/release` 接收 `{"model_key":"profile:sample"}` 或 `{"seat":0}`。续租带 `"renew":true`。默认 120 秒，监听器每 30 秒续租。端口 61494 上实测剩余时间从 120 降至 93，再回到 117 秒。
- CLI 用 `--debugger` 和本机私有凭据，默认区分终端和各监听进程。浏览器按 WebSocket 分配身份，断开即清理。自建客户端应固定发送 `X-Debugger-Id` 和私有的 `X-Debugger-Token`（24 至 128 位，允许英文字母、数字、短横线和下划线）。只复制显示名不能解锁。无令牌的旧客户端按 HTTP 连接区分。
- [端口 62018 的 HTTP 请求和结果摘录](verification/workflow-v2/debug-http.json)中，Alice 调整 sample 质量 14 → 17 kg。Bob 同房调参、跨房申请、调参、回滚和代解锁均返回 **409**，提示「profile:sample 正由 Alice 调试，租约剩余 120 秒」。与此同时 Bob 改 heavy 阻尼 190 → 135 成功，Alice 解锁后 Bob 再改 sample 立即返回 **200**。自动测试另测续租、过期、同名伪装和 CAD 冲突。

**房间**　`GET /api/rooms` 查看列表，`POST /api/rooms` 建房，`DELETE /api/rooms/{id}` 删除非默认房。原地址继续进入 `default`。页面、WebSocket、状态、刷写、传感器和回放用 `?room=design` 选择房间，CLI 用 `--room design`。各房间独立维护物理线程、席位和回放。空闲子房阻塞等待新命令，`--idle-timeout` 可配置回收秒数，默认关闭。

- `--max-rooms` 可设 1 至 16，默认 4。两组四房测试创建第 5 间均返回 **429**「已达到房间数上限 (4/4)，请加入现有房间或关闭空闲房间」。
- [并发回归](../tests/test_workflow_v2.py)将上限设为 3。8 个请求争最后一间，1 个 201、7 个 429。删除后可再建。检查了目标线程退出、World 弱引用消失和其他房间回放不受影响。

```sh
python tools/rmsim_cli.py rooms create design --field ul1 --seat-profiles sample heavy --url http://127.0.0.1:18765
python tools/rmsim_cli.py tune --room design --seat 1 --damping 135 --debugger mech --url http://127.0.0.1:18765
python tools/rmsim_cli.py unlock profile:heavy --room design --debugger mech --url http://127.0.0.1:18765
```

## 3. 软件依赖与 Mac 四房实测

Mac 为 Apple M2 Pro，10 核、16 GiB，macOS 27.2.1 arm64。使用 Python 3.12.0、NumPy 2.5.5、MuJoCo 4.1.0、aiohttp 3.14.5、Node v24.24.0 和 Chrome 159.0.8154.108。

| 环节 | 实测与所需软件 |
|---|---|
| CAD | GLB / glTF 使用标准库和项目已有的 NumPy 等依赖，无需另装 CAD 内核。STEP / STP 在导入端可用 `uv pip install --python .venv-Darwin/bin/python cadquery-ocp-novtk==7.9.3.1.1`。本轮用临时安装的 OCP 实际写出和读入 1785 个实体的 STEP 测试装配。 |
| C/C++ | 本机 Apple clang 14.0.3 报 `No available targets are compatible with triple "wasm32-unknown-unknown"`，PATH 中也无 wasm-ld。现有环境的 Zig 0.13.0 通过 [build_drive.py](../tools/build_drive.py) 真正编译成功。comfort.cpp 产物 416 B，首次构建命令用时 686.7 ms。C11 小程序 173 B，502 ms。两者自检均 128 组、0 失败。 |
| 补装编译器 | 若开发机缺少工具链，项目环境同步后运行 `uv pip install --python .venv-Darwin/bin/python ziglang==0.13.0`。Ubuntu 将路径换为 `.venv-Linux/bin/python`，也可用支持 wasm32 的 LLVM 和 wasm-ld。预编译包无需编译器。 |
| 自检、服务与客户端 | 两端 WASM 检查可用 Node.js，无需 npm 包。macOS 另有系统 osascript。隐藏 Node 后，端口 61337 热缓存下一条 quickstart 完成 CAD、编译、双端检查、启动、建房、加锁及刷写，用时 0.959 s。Ubuntu 应提供 Node。普通浏览器需 WebGL 2、Worker 和 WASM，运行时无需本地 Python。 |

仿真不依赖 CAD 加密狗、独显工作站、STM32、C 板、ST-Link、J-Link、CAN 适配器或硬件在环台架。实车烧录、总线和传感器校准另见[工程审计](sim2real-audit.md)。本次只在 Mac 和 Chrome 实跑，未在 Edge、Safari、Windows 或联想 Ubuntu 实测。

### 性能及边界

```sh
python -m tools.benchmark_rooms
python -m tools.benchmark_rooms --field ul3 --profile sentry
```

[脚本](../tools/benchmark_rooms.py)独立启动临时服务，每阶段稳定 0.6 秒后测 3 秒，每个活跃房间一个 WebSocket 驾驶员。通过 macOS `proc_pid_rusage` 读取服务进程驻留字节与 CPU 时间，按 Mach 时基换算。CPU 100% 对应一个逻辑核。各房间共享进程，表中为**整个服务的 RSS 和 CPU**，不计驱动器、编辑器和浏览器。原始数据含每房时间与输入序号，见 [UL1 样车](verification/workflow-v2/mac-ul1-sample.json) 和 [UL3 哨兵](verification/workflow-v2/mac-ul3-sentry.json)。

| 房间数 / 驾驶中 | UL1 RSS MiB | UL1 CPU % | UL3 RSS MiB | UL3 CPU % |
|---|---:|---:|---:|---:|
| 1 / 0 | 73.844 | 1.347 | 119.766 | 6.770 |
| 2 / 0 | 74.516 | 1.805 | 144.797 | 7.084 |
| 3 / 0 | 75.000 | 0.802 | 169.531 | 6.679 |
| 4 / 0 | 75.859 | 1.217 | 191.453 | 6.564 |
| 4 / 1 | 76.531 | 19.536 | 192.188 | 48.891 |
| 4 / 2 | 76.859 | 31.287 | 193.094 | 65.859 |
| 4 / 3 | 77.234 | 39.379 | 193.859 | 91.341 |
| 4 / 4 | 77.547 | 41.510 | 194.859 | 126.703 |
| 4 / 0 全断开 | 77.547 | 1.633 | 173.172 | 6.196 |
| 1 / 0 删除子房 | 77.375 | 1.619 | 173.000 | 7.146 |

从 1 间到 4 间，平均每新增一间空房的 RSS 增量为 UL1 **0.672 MiB**、UL3 **23.896 MiB**。所有空房仿真时间增量为 0，新增空房没有显著增加 CPU。删除房间会释放模型引用，分配器可能保留驻留页，RSS 未即刻恢复到启动值。

复测四房同时驾驶，每房 3 秒内推进 3.000 至 3.016 仿真秒，输入序号增加 180 至 181。[首轮 UL1](verification/workflow-v2/mac-ul1-first.json) 也达到实时。[首轮 UL3](verification/workflow-v2/mac-ul3-first.json) 与其他任务并行时，四房在 3 秒内各只推进 0.522 至 0.720 秒，两房仍达到实时。两轮间也有空闲通知优化，无法把差异归因于单一因素。**高负载时建议先开两间 UL3**。四间是容量上限，短测不保证满员、连续渲染或自主导航的性能。联想可在独立环境运行相同命令评估容量。仓库已有[联想 Ubuntu 单房记录](verification/v03/README.md)（UL3 六车双雷达约 500 Hz）和[Mac、Ubuntu 编译对照](verification/v04/README.md)（原始 C 底盘组合包散列相同）。这些历史数据无法证明本版在联想上的四房性能。

## 4. 全量回归

```sh
.venv-Darwin/bin/python -m unittest discover -s tests -p "test_*.py"
.venv-Darwin/bin/python -m tools.check_live_ui
```

第二条命令在三个临时端口准备场景，然后以 `"$NODE" --test tests/*.mjs` 运行全部 JS 和实机 Chrome 测试。需要可用的 Node、Playwright 和 Chrome。复跑时将 `NODE` 指向 Node 可执行文件，保证 Node 能解析 Playwright，浏览器通道选 `chrome`。Python 本轮使用临时 OCP、UC 校验缓存，并将 `RM_REFERENCE_ROOT` 指向同时包含 `rm-ecat` 与 `research/rm-cboard-control` 的参考数据目录。缺少这些可选输入时，部分既有用例会跳过或只验证缺依赖提示。

- Python **377 项通过，0 失败，0 跳过**，最终一轮用时 688.124 秒。包括 Odin1 零作弊、视觉零真值、RMUL 2027 规则与混编车队测试。
- JS 与 Chrome **34 项通过，0 失败，0 跳过**，用时 27.414 秒。并行运行两套 Chrome 时曾有一次页面加载超时，未改超时门槛，单独完整重跑通过。
- 新增 [CLI 链路](../tests/test_quickstart.py)、[房间与租约](../tests/test_workflow_v2.py) 和 [Chrome 联调](../tests/test_flash_ui.mjs) 回归，覆盖坏源码不发布、几何改版、断开清锁、跨房调试、并发上限、GPU 释放和实测车速。
