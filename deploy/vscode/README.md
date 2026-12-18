# 用 VS Code 完成编译、仿真刷写、试车与回滚

**刷写目标是仿真房间的一个席位。** 开发机编译运动程序，服务端校验并发布席位版本，驾驶员浏览器在独立 Worker 运行 WASM，MuJoCo 根据输入推进物理。此流程不连接实车总线，也不烧录 MCU。内置车型可以直接在比赛房刷写，无需另开调试房。

## 直接刷写 8765 比赛房

在已配置的工作区打开 **Tasks → Run Task**，选 **RM-Sim: Live Match · CrossTunnel · Seat 1 (Watch)**、**RM-Sim: Live Match · Sentry · Seat 0 (Watch)** 或 **RM-Sim: Live Match · Heavy · Seat 2 (Watch)**。三个任务都连接本机现有的默认比赛房。macOS 直接读取本机密钥文件，其他系统可通过环境变量 `RMSIM_KEY` 提供密钥。先确认 UL3 混编阵容，红方 02 是过洞步兵（索引 1），红方 01 是哨兵（索引 0），红方 03 是 CAD「重装」（索引 2）。蓝方对应索引 4、3、5。手动换过阵容时以 `status` 为准。

在 Mac 仓库根目录可直接运行以下任一行。三行依次监听过洞步兵、哨兵和重装。去掉 `--watch` 即为单次刷写。`--vehicle` 可以传底盘 JSON 或组合包，传组合包时只取其中的 `vehicle`，程序由本次指定的源码编译。

```sh
.venv-Darwin/bin/python tools/rmsim_cli.py quickstart profiles/control/ethercat.cpp --vehicle profiles/import-example.json --url http://127.0.0.1:8765 --key-file "$HOME/Library/Application Support/NYUSH-RM-Sim/lan.key" --seat 1 --watch
.venv-Darwin/bin/python tools/rmsim_cli.py quickstart profiles/control/ethercat.cpp --vehicle profiles/ethercat.rmcar.json --url http://127.0.0.1:8765 --key-file "$HOME/Library/Application Support/NYUSH-RM-Sim/lan.key" --seat 0 --watch
.venv-Darwin/bin/python tools/rmsim_cli.py quickstart profiles/control/heavy_ethercat.cpp --vehicle profiles/heavy-ethercat.json --url http://127.0.0.1:8765 --key-file "$HOME/Library/Application Support/NYUSH-RM-Sim/lan.key" --seat 2 --watch
```

驾驶[重装](../../docs/HEAVY_REPORT.md)时按 **H** 装头，机械臂归位后再按 **H** 拆头。按 **K** 可刷写 `profiles/heavy-ethercat.rmcar.json`、调参或回滚。席位 2 和 5 共用跨房间独占锁 `profile:heavy`，各自保留 12 版历史。

要连接 Lenovo，将地址换成 `http://10.209.84.51:8765`，使用该房间的密钥。直接在 Ubuntu 上运行时用 `.venv-Linux/bin/python` 和 `--key-file "$HOME/.config/rm-sim/lan.key"`。不要把密钥写进任务或提交到 Git。

1. 在驾驶员浏览器选中目标席，等「已启用 · r版本号 · 名称」。按 W 试车。将 `ethercat.cpp` 的 `cmd.boost ? 1.f : .5f` 改为 `cmd.boost ? 1.f : .85f` 并保存。自检通过后，普通档目标从 0.75 变为 1.275 m/s，实测速率受轮组、功率和地面影响。
2. 控制程序菜单可以切到标准驾驶或重新启用房间程序。按 K 调参或回滚，按 M 看遥测。选同一内置车型重新刷写可清除程序并恢复默认参数。切换车型会重开本局。使用哨兵导航前松开运动键和刹车，移动或制动可接管。
3. Ctrl+C 停止监听并释放本次取得的车型锁。正在监听时，其他调试者改同一车型会收到 HTTP 409。监听期间可在同机 CLI 用监听器输出的 `--debugger` 身份调参，保存时会重新应用包内参数。

以下示例先停止监听，再在同一终端查询、调参和回滚。每席保留最近 12 个版本。

```sh
keyfile="$HOME/Library/Application Support/NYUSH-RM-Sim/lan.key"
.venv-Darwin/bin/python tools/rmsim_cli.py status --key-file "$keyfile"
.venv-Darwin/bin/python tools/rmsim_cli.py tune --key-file "$keyfile" --seat 1 --max-linear 1.6 --max-angular 2.4 --linear-accel 3 --angular-accel 6 --wheel-torque 2.5
.venv-Darwin/bin/python tools/rmsim_cli.py rollback --key-file "$keyfile" --seat 1
.venv-Darwin/bin/python tools/rmsim_cli.py unlock --key-file "$keyfile" --seat 1
```

## 1. 准备工作区

在 VS Code 中打开仓库根目录，先按平台创建 Python 3.12 环境。[任务](../../.vscode/tasks.json)直接使用下列解释器路径，参数通过进程数组传递。路径有空格时在输入框填原路径即可，无需额外引号。

macOS 和 Linux 使用终端执行以下命令。

```sh
export UV_PROJECT_ENVIRONMENT=".venv-$(uname -s)"
uv sync --locked --python 3.12
. "$UV_PROJECT_ENVIRONMENT/bin/activate"
```

Windows 使用 PowerShell。若已安装 uv，也可直接用 `uv` 替代随库程序。

```powershell
$env:UV_PROJECT_ENVIRONMENT = ".venv-Windows"
.\runtime\uv.exe sync --locked --python 3.12
.\.venv-Windows\Scripts\Activate.ps1
```

终端无法激活脚本时，后续命令中的 `python` 可换成 `.\.venv-Windows\Scripts\python.exe`。任务和终端均从仓库根目录运行。

| 用途 | 准备 |
|---|---|
| CLI 与房间 | 使用项目锁定依赖。WASM 校验在开发机和房间服务器都需要可用的 JavaScript 运行时，优先使用环境变量 `NODE` 指定的可执行文件或 PATH 中的 Node.js。macOS 还有系统 `osascript` 后备路径。无需安装 npm 包。 |
| 本地编译 C / C++ | 可用支持 wasm32 的 `clang`、`clang++` 和 `wasm-ld`，或使用装有 `ziglang==0.13.0` 的 Python。可用 `RM_ZIG_PYTHON` 指定装好 Zig 的解释器。处理已编译的 WASM 和组合包无需本地 C 编译器。 |
| 调试 Python | 安装 VS Code 的 Python 与 Python Debugger 扩展。用 **Python: Select Interpreter** 选择项目的 `.venv-Darwin/bin/python`、`.venv-Linux/bin/python` 或 `.venv-Windows\Scripts\python.exe`。 |
| CAD | GLB / glTF 使用项目现有依赖。STEP / STP 导入端另需 OCP，见[标注与导入规范](../../docs/cad-annotation-spec.md)。房间服务器只读已转换的包。 |

需要本地 Zig 或 OCP 时，按需将下面对应的包安装到已激活环境。Windows 没有全局 uv 时使用 `.\runtime\uv.exe pip install …`。重新同步锁定环境后需复核可选包。若用独立工具环境，请在启动 VS Code 前设置 `RM_ZIG_PYTHON` 和 `NODE`，确保任务进程也能读取它们。

```sh
uv pip install ziglang==0.13.0
uv pip install cadquery-ocp-novtk==7.9.3.1.1
```

## 2. 一键导入、运行与实时调试

准备好上述软件后，在已信任的工作区执行 **Tasks: Run Task → RM-Sim: One-Click Real→Sim & Live Tune (Watch)**。这个任务没有参数弹窗。它用仓库里的哨兵 GLB、标注和 `comfort.cpp`，指向本机 18765 端口的 0 号席。确认这个端口空闲或已运行自己的调试房间。若 18765 已被 SSH 隧道占用，请先将任务地址改成其他空闲端口。参见[实测结果和依赖核对](../../docs/workflow-verification.md)。等效命令如下。

```sh
python tools/rmsim_cli.py quickstart profiles/control/comfort.cpp --cad local-models/sentry.glb --manifest profiles/cad-import-example.json --id sentry-live --url http://127.0.0.1:18765 --auto-start --watch --open
```

1. 开发机读取标注并核对几何、质量和惯量，再编译 C++、封装控制包并运行 128 组自检。首次失败时不会启动房间或获取锁。检查终端的 `validation.warnings`。哨兵示例的保守包围盒有重叠，仍需在 CAD 中复核轮组扫掠间隙。
2. `--auto-start` 仅在本机 HTTP 端口拒绝连接时启动回环服务。若已有服务，沿用现有房间和准入设置。自动启动的 UL1 标准样车服务使用相同的 `RMSIM_KEY`，录像默认保存在 `results/quickstart-recordings/<端口>/`。通过 `--room` 指定非默认房间时，首次自动启动会一并创建它。对已有服务先用下方 `rooms create` 创建缺少的房间。
3. 程序获取目标车型调试锁，服务端再次检查控制器并按席位刷写。`--open` 打开浏览器。确认已坐入红方 01，看到左下角「已启用」后用 W、Shift、空格试车。
4. 保存控制源码、头文件、CAD、旁注或选用的底盘参数文件，`--watch` 重新执行检查和刷写。保存有误时保留上一版。只改控制器时复用车型，只更新本席程序。若修改几何、质量或悬挂旁注，监听器生成带内容散列的新 ID，切换车型并开启新局。原始 ID 和当前版本在监听期间都受锁保护。下次重新启动任务时请把 `--id` 改成上次输出的新版 ID 或一个新 ID，避免与已注册的旧几何冲突。
5. **Live Mechanical Tune** 可与监听同时使用。调试者 ID 填入监听终端返回的 `lock.debugger_id`，使用相同电脑、账号和服务地址。下次源码或旁注保存会重新应用包内参数。若需保留调整，请将验证过的参数同步到源配置。
6. 在终端用 Ctrl+C 或在 VS Code 中执行 **Tasks: Terminate Task** 停止监听并释放本次新取得的锁。异常退出时由服务端超时回收。自动启动的房间会保留供继续试车，首次命令输出中的 `server_pid` 表示本次新启动的进程，复用服务时该值为空。结束试车后先核对进程与使用者，再按需停止自己启动的调试服务。

替换任务中的输入路径即可使用自有装配体或控制程序。也可只刷写单个控制程序、现有控制包或机械参数。省略 `--watch` 时，刷写成功即返回。

```sh
python tools/rmsim_cli.py quickstart profiles/control/comfort.cpp --vehicle profiles/import-example.json --auto-start --watch --open
python tools/rmsim_cli.py quickstart profiles/demo.rmcar.json --auto-start --open
python tools/rmsim_cli.py quickstart --vehicle profiles/sample.json --auto-start
```

### 分房与车型互斥

所有获准进入房间的成员都可以调试、重置、暂停和切换车型。不同房间各自维护场地和物理状态。同一服务器中的 `profile:sample`、`profile:heavy`、`profile:sentry`、`profile:cross` 和各个 `custom:<id>` 各有一把跨房间共享的锁。只有持有者可以继续改动该模型。调试者可并行操作不同模型。

```sh
python tools/rmsim_cli.py rooms list --url http://127.0.0.1:18765
python tools/rmsim_cli.py rooms create design --field ul1 --seat-profiles sample heavy --url http://127.0.0.1:18765
python tools/rmsim_cli.py quickstart profiles/control/comfort.cpp --url http://127.0.0.1:18765 --room design --debugger mech-1
python tools/rmsim_cli.py locks --url http://127.0.0.1:18765
python tools/rmsim_cli.py tune --url http://127.0.0.1:18765 --room design --debugger mech-1 --damping 130
python tools/rmsim_cli.py unlock profile:sample --url http://127.0.0.1:18765 --room design --debugger mech-1
python tools/rmsim_cli.py rooms delete design --url http://127.0.0.1:18765
```

- 不指定房间时使用 `default`。浏览器、CLI 和任务 URL 也支持 `http://127.0.0.1:18765/?room=design`。默认上限 4 间，计入默认房间。服务器可设 `--max-rooms 1` 至 `--max-rooms 16`。删除会终止目标房间，请先与成员确认。
- CLI 默认给当前终端和各监听进程分配不同 ID。连续操作可显式指定 `--debugger` 或设置 `RMSIM_DEBUGGER`。本机凭据保存在 `~/.config/rm-sim/debugger.key`，不要共享或提交。不同浏览器标签页使用各自的 WebSocket 身份。
- 默认租约 120 秒，成功刷写、调参和心跳续期。出现 HTTP 409 时按提示联系持有者或等待到期。用 `unlock` 或 **Release Model Debug Lock** 释放自己当前席位的锁。跨车型回滚后，可指定之前车型的完整模型键释放。跨房间多人同时使用同一台开发机时不要共用调试者 ID。

### 需要逐步检查时

1. 打开「运行和调试」，选择 [RM Sim · 隔离调试房间](../../.vscode/launch.json)，按 **F5**。指定空闲端口，例如 18765。该配置只监听本机，使用 UL1 标准样车，录像写入 `results/vscode-recordings/`。也可使用下方命令启动同样的房间。
2. 浏览器打开 `http://127.0.0.1:18765/`，坐入首席，确认状态为驾驶。**首席索引为 0**。先松开控制键，结束录制、退出回放，等场地加载完毕。
3. 在命令面板执行 **Tasks: Run Task**，选择 **Build Controller Firmware (WASM / Bundle)**，默认输入 `profiles/control/comfort.cpp`。也可以按 macOS 的 **⇧⌘B** 或 Windows / Linux 的 **Ctrl+Shift+B**。终端打印输出路径，编译器的文件、行列与错误会进入「问题」面板。
4. 运行 **Run Offline Controller Check (128 cases)**，选择 `results/comfort.rmcar.json`。确认 `status=passed`、`combinations=128`。未装编译器时可跳过构建，直接自检并刷写随库 `profiles/demo.rmcar.json`。
5. 选择 **Flash to Remote Server**，把 URL 改为刚才的临时房间，席位填 0，无密钥时在密钥框直接回车。此任务也支持任意本机端口。**Flash to Local Simulation** 固定发往本机 8765，仅在目标确为该房间时使用。
6. 查看命令输出的 `revision`、`diff`、`tuning` 和 `rollback_depth`。已连接的浏览器会提示版本变化，驾驶员左下角出现「已启用 · r版本号 · 名称」后再按 W、Shift 和空格试车。无需刷新。观战者能看到版本，只有该席驾驶员运行对应程序。

以下命令可以在两个终端复现以上步骤。端口被占用时统一换成其他空闲值。若刚刚使用了一键任务，请先结束监听，核实已有房间并跳过重复启动步骤。

```sh
python server.py --port 18765 --field ul1 --profile sample --recordings results/vscode-recordings
```

```sh
python tools/rmsim_cli.py build profiles/control/comfort.cpp
python tools/rmsim_cli.py check results/comfort.rmcar.json
python tools/rmsim_cli.py status --url http://127.0.0.1:18765
python tools/rmsim_cli.py flash results/comfort.rmcar.json --url http://127.0.0.1:18765 --seat 0 --run-check
```

### 连接 Mac 和 Lenovo

| 目标 | URL | 任务 |
|---|---|---|
| 独立调试房间 | `http://127.0.0.1:18765` 或自行选择的空闲端口 | 使用可输入 URL 的任务，核对实际端口 |
| Mac 本机房间 | `http://127.0.0.1:8765` | 在 Mac 上用 **Flash to Local Simulation (127.0.0.1:8765)** |
| Lenovo Ubuntu 房间 | `http://10.209.84.51:8765` | **Flash to Remote Server**，核对 URL、密钥与席位 |

两端均需运行带刷写 API 的版本。**Simulation Flash Status** 可先查询各席的车型和版本。回环地址始终指向运行任务的那台电脑。调参、监听、回滚和 CAD 上传任务默认指向 18765，需要自行填入同一个目标 URL。

- 密钥房间使用 `--key`、`--lan-key-file` 或 `--lan` 配置。VS Code 密钥框只输入密钥值，经任务进程的 `RMSIM_KEY` 传入。勿写入仓库、截图或任务参数。无密钥的本机房间和获准的 `--peer` 客户端可留空。
- CLI 接受 `--key`、邀请链接的 `#key=…`、`#密钥值`、`?key=…` 或环境变量 `RMSIM_KEY`。推荐只用一种方式。显式参数和带密钥链接可能出现在进程列表、浏览历史与日志中。HTTP 链路没有加密，限可信网络使用。跨网络访问请沿用[已配置的 HTTPS 入口](../../docs/multiplayer-access.md)。
- 在浏览器粘贴完整邀请链接。HTTP 客户端需自行将密钥带入查询参数，片段不会自动发送到服务器。CLI 和网页已处理这一步。不要把密钥直接放进任务的 URL 输入框。

## 3. 嵌入式组的保存与刷写循环

从 [comfort.cpp](../../profiles/control/comfort.cpp) 或 [team.cpp](../../profiles/control/team.cpp) 开始，保持 [drive.h](../../profiles/control/drive.h) 的 ABI。C++17 实现 `Motion update(const Input &in)`，C11 实现 `Motion update(const Input *in)`。程序只接收 dt、标量车速、偏航角速度、归一化输入、加速与制动。输出按前、左、逆时针排列，单位为 m/s、m/s、rad/s。模块上限 256 KiB，不能导入宿主函数或声明启动函数。上传校验要求与 drive.h 完全相同的参数和返回类型，初始线性内存至多 256 页，初始函数表至多 4096 项。

- **Build Active Controller with Chassis JSON** 将当前编辑器中已保存的源码或 WASM 与指定底盘组合。省略 `--vehicle` 时，随库 `profiles/control/heavy_ethercat.cpp` 自动配对 `profiles/heavy-ethercat.json`，其他源码和 WASM 使用标准样车参数。已有 `.rmcar.json` 和纯底盘 JSON 自带参数，不再传 `--vehicle`。
- **Watch & Auto-Flash on Save** 启动时立即构建、自检并刷写。后续保存触发下一轮，编译或自检失败时保留已生效的版本。使用「终止任务」或 Ctrl+C 停止监听。回滚或单独调参前先停监听，防止下一次保存重新刷写。监听直接发送构建结果，需要归档时另执行 `build`。
- 多文件工程可重复传 `--unit` 与 `-I`，将需要监听的额外源文件与头文件目录显式列出。只编译可信的本地纯运动代码，板级 HAL、RTOS、串口等依赖应从此入口分离。

```sh
python tools/rmsim_cli.py build profiles/control/team.cpp --vehicle profiles/import-example.json --output results/team.rmcar.json
python tools/rmsim_cli.py build web/comfort.wasm --vehicle profiles/import-example.json
python tools/rmsim_cli.py build profiles/import-example.json
python tools/rmsim_cli.py watch profiles/control/team.cpp --vehicle profiles/import-example.json -I profiles/control --url http://127.0.0.1:18765 --seat 0
```

纯底盘输出为 `results/<名称>.json`，自检覆盖 128 种按键的默认速度映射。带程序时，自检运行与 [浏览器 Worker](../../web/drive-worker.js) 相同的测试函数，对 WASD、Q/E、Shift 共 128 种组合各做正常和制动两次调用，检查非有限值、超限、制动残留与异常。检查读取限幅前的输出。需要比较物理轨迹时，另用 `python -m tools.drive_check --output results/drive.json` 建立默认样车基准，再对目标车型实测同一输入。

**断点定位**　F5 的「构建当前文件」和「离线控制器自检」调试 Python 包装、参数与报告。可在 `tools/rmsim_cli.py` 的 `build`、`check` 处停下。调试房间可在 `arena/flash.py` 的 `Flash.apply`、`arena/world.py` 的 `apply_tuning` 观察前后差异，断点暂停会影响时序。调试 WASM 时在浏览器开发者工具的 Worker 上检查 `drive-worker.js` 中的输入与输出。默认模块剥离符号，F5 不提供板级单步调试。

## 4. 机械组的单席调参和回滚

先查询现场参数，再用 **Live Mechanical Tune** 填入车身质量 kg、单角弹簧刚度 N/m 和单角阻尼 N·s/m。任务同时写入这三项，默认值来自标准样车。做单变量对照时用 CLI 只传需要改动的字段。

```sh
python tools/rmsim_cli.py status --url http://127.0.0.1:18765
python tools/rmsim_cli.py tune --url http://127.0.0.1:18765 --seat 0 --mass 16 --spring 3800 --damping 130
python tools/rmsim_cli.py tune --url http://127.0.0.1:18765 --seat 0 --max-linear 0.8 --max-angular 1.0
python tools/rmsim_cli.py rollback --url http://127.0.0.1:18765 --seat 0
```

- 标准样车与通用 CAD 车采用组合包的底盘字段。质量指簧上部分，惯量在固定形状和质心下按质量比例缩放。通用 CAD 车还需符合预载和行程约束。发布新控制器时确认包内机械参数，防止覆盖刚调好的值。
- 重装的质量指含四轮、机械臂和可拆头部的整车质量。调参按比例更新质量、惯量和悬挂预载，保留机械臂当前进度。
- 内置哨兵和过洞步兵直接应用组合包的运动程序和八项参数。质量仅指车架根刚体，哨兵按各轮载荷重新计算弹簧预载。单独使用 `tune` 同样会影响键盘驾驶。云台、发射机构、传感器和裁判功率限制继续工作。调参后记录静沉、回弹、直线速度、角速度和制动距离。
- **Rollback Last Flash** 每次取出该席上一份配置，发布一个新版本号。上例第一次回滚只撤销限速，重复一次才撤销质量和悬挂修改。历史按席位保留最近 12 份，保存在内存。服务重启、重新加载房间或本席通过旧入口重新应用底盘后，请先复查回滚深度。回滚不倒放时间，也不删除已注册车型。
- 同车型刷写保持现场位置。房间因物理异常暂停时也可以回滚，恢复过程会重建世界并保持暂停，检查后由任一成员继续。切换车型或跨车型回滚会为全场开启新局并保留座位。若显示「加载中」或「制动」，先松开输入，核查版本和报错后重新刷写或回滚。本地手动覆盖时看「本机覆盖」状态，重新选座或下一次刷写会重新同步。

### 单变量调参对照

本分支在 macOS 上用 UL1 标准样车做了以下仿真实验。保持默认驱动、弹簧、阻尼和限速，只调整 0 号席的簧载质量。为了比较相同起点，每轮主动调用 `World.reset()`，两车制动 500 个物理步，记录 0 号车根刚体的 Z 坐标，然后给它全速前进输入 `(1, 0, 0, True, False)` 持续 120 步。每步 2 ms，另一车全程制动。

| 0 号席配置 | 静置后 Z 坐标 | 加速 240 ms 后的车速 |
|---|---:|---:|
| 默认 14 kg | 150.735 mm | 0.3462 m/s |
| 仅执行 `tune --mass 20` | 146.359 mm | 0.2860 m/s |
| 回滚到 14 kg | 150.735 mm | 0.3462 m/s |

这些数值用于核对同一仿真版本的变化方向和回滚效果。实车对比时要先把测高点换算到同一基准，也要对齐输入开始时刻和实际载荷。

## 5. 把标注 CAD 与程序一起装入房间

先运行 **Import Annotated CAD + Controller into Simulator**。所有默认输入可直接使用随库哨兵 GLB、旁注和示例控制包。检查输出的 `validation.json`，再运行 **Upload & Flash Imported CAD**，输入相同车型 ID、目标 URL、席位和密钥。等效命令如下。

```sh
python tools/rmsim_cli.py import-cad local-models/sentry.glb --manifest profiles/cad-import-example.json --controller profiles/demo.rmcar.json --id sentry-demo
python tools/rmsim_cli.py check local-models/custom/sentry-demo
python tools/rmsim_cli.py flash local-models/custom/sentry-demo --url http://127.0.0.1:18765 --seat 0 --run-check
python tools/rmsim_cli.py flash custom:sentry-demo --url http://127.0.0.1:18765 --seat 1
```

1. 自有模型按[标注规范](../../docs/cad-annotation-spec.md)命名零件，或用旁注映射现有装配。仅用零件命名时，CLI 可省略 `--manifest`。控制器可由旁注指定，也可用 `--controller` 显式传入源码、WASM 或组合包。只有导入端读取原始 CAD 和源码。
2. `local-models/custom/<id>/` 中的 `model.json` 描述 FLU 机械模型，`model.glb` 用于展示，`controller.rmcar.json` 可选。导入时保留 CAD 的质量和悬挂。核对质量、惯量、四轮接地、净空、预载、坐标与散列。示例仅复用哨兵几何与底盘标注，专用上装、导航和裁判角色不会随 GLB 自动复制。
3. 上传目录或其中的 `model.json` 会注册整包。之后用 `custom:<id>` 可直接选择已注册车型。相同 ID 的几何和物理模型保持不变。重新上传同一模型的新控制包只对当前席位生效，变更几何或永久绑定程序时请换新 ID。
4. 浏览器也可从「场地菜单 → 本席车辆 → 刷写、调参与回滚」指定目标席位，选择已注册车型，或多选同一目录下的 `model.json`、`model.glb` 和已绑定的 `controller.rmcar.json`，点击「刷写到目标席位」。`validation.json` 可附，服务端会重新验证。自定义车按 **M** 查四轮遥测，按 **K** 可再次打开刷写窗口。

## 6. 视觉组与整车回归

| 阶段 | 建议记录与核对 |
|---|---|
| 仿真基线 | 记录源码提交、席位、房间版本、控制器与 CAD 散列、标定和权重。按 **O** 查看操作手画面，**N** 切换装甲检测显示。用 `RM_CAMERA_CONFIG`、`RM_ARMOR_CONFIG`、`RM_ARMOR_MODEL` 指向独立实验副本，在新建的调试房间复测。 |
| 台架与实车 | 将通过对照的纯运动代码接到板级工程，按车队流程构建和烧录。同步采集曝光、IMU、编码器、轮速、命令和反馈。先做不输出控制的实拍回归。装甲依赖本机位姿，机关仍用仿真几何，详见[工程审计](../../docs/sim2real-audit.md)。 |
| 实车返回仿真 | 先对齐采集和接收时间，再比较阶跃、静沉、滑移和帧延迟。按残差单项调参、重放相同工况、保留独立验证段。房间录像只保存仿真状态，原始相机与 rosbag2 回放仍需采集和转换适配器。 |

## 7. 接口与故障定位

| 请求 | 用途 |
|---|---|
| `GET /api/flash/status` | 房间配置及每席的 `profile`、`revision`、`controller`、`cad`、`chassis`、`drive`、`tuning`、`limits` 和 `rollback_depth`。 |
| `POST /api/flash` | 请求必须含整数 `seat`，再选 `bundle`、`vehicle`、`tune`、`profile`、`robot` 中的一项。完整底盘或控制包可附布尔值 `run_check`。调参示例为 `{"seat":0,"tune":{"spring_n_per_m":3800}}`。 |
| `POST /api/flash/rollback` | 只提交 `{"seat":0}`。成功后的 `diff` 按字段列出旧值与新值。 |
| `GET /api/robots`、`GET /local-models/custom/<id>/model.glb` | 查看内置与已导入车型，按合法 ID 获取模型。 |
| `GET /api/flash/controller/<seat>?revision=<版本>` | 浏览器根据 WebSocket 状态按需取程序。过时版本不能覆盖新程序。 |
| `GET /api/debug-lock/status`、`POST /api/debug-lock/acquire`、`POST /api/debug-lock/release` | 查看、获取或释放模型锁。写请求以 `model_key` 或 `seat` 指定单个目标。 |
| `GET /api/rooms`、`POST /api/rooms`、`DELETE /api/rooms/<id>` | 列出、创建或删除房间。达到上限时返回 HTTP 429。 |

`controller` 是当前 WASM 字节的 SHA-256，无绑定时为空。`cad` 对内置车取模型定义中的 hash，对导入车取 GLB 的 SHA-256。`chassis` 对当前参数的规范 JSON 取 SHA-256。`drive` 表示仿真中的轮组驱动实现。刷新、重连或换座时，浏览器按服务端发布的版本重新取程序。旧版请求和跨局的延迟上传会被拒绝，重新刷写前先核对状态。

接口沿用房间的 Host、Origin、peer 和密钥校验。能通过房间准入的客户端均可调用刷写 API，密钥应只发给可信调试成员。写请求使用未压缩的 `application/json`。刷写请求体上限 24 MiB，GLB 上限 16 MiB。HTTP 403 先核对房间和密钥，400 查席位、字段、底盘和回滚深度，409 检查车型调试锁，413 检查文件大小，429 检查房间上限，415 检查请求格式，503 等待加载或繁忙状态结束。提交超时先查 `status`，避免重复刷写。命令成功后若程序没有生效，核对当前驾驶席、浏览器徽标与 Worker 错误，再决定是否回滚。

### 可复现的回归环境

准备好项目依赖、WASM 编译器与 Node.js 后，在仓库根目录运行下列命令。第一条下载并校验固定 UC 参考资源。外部 C/C++ 源码对比测试还需设置 `RM_REFERENCE_ROOT`，指向包含 `rm-ecat/` 和 `research/rm-cboard-control/` 的参考目录。STEP 测试有 OCP 时实际构造装配体，无 OCP 时验证缺依赖提示。

```sh
python -c "from tools.scene import reference; reference()"
python -m unittest discover -s tests -p "test_*.py"
python -m tools.check_live_ui
```

最后一条需要能从 Node.js 加载 Playwright，并安装 Chrome。脚本为样车、哨兵和混编创建独立的临时回环房间，设置浏览器测试环境变量后调用 Node 运行全部 `tests/*.mjs`。单独运行 Node 命令而没有准备这些地址会跳过联机测试。
