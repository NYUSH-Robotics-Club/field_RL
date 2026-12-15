# RMUC 场地 · 能量机关观察窗

在项目根目录用仿真环境启动本地房间，浏览器打开 <http://127.0.0.1:8765/>。

```sh
python -B server.py --field uc --profile sample
```

也可以从网页场地菜单选择 **RMUC 2027** 和任意车型或混编阵容。切换场地和车型会重新开局，打开观察窗无需切换席位。仿真时钟在有人入座后开始走动。

- 点击右上角的 **风车** 或按 **B**。主画面复用车载视角，左上角显示场内固定机位的特写、点亮扇叶数和仿真时间。观察期间隐藏车载状态字层，方便查看特写。
- 再按 **B** 或再次点击按钮返回上一个视角。直接选择其他相机也会关闭观察窗。其他浏览器的视角不受影响。
- 房主按 **P** 暂停或继续。暂停时风车停在当前画面，重置后从初始画面重新开始。录像回放和拖动进度条使用录像帧的仿真时间。切换到 UL 后观察窗和按钮会消失。

## 驾驶席视觉开关

驾驶配有云台的哨兵或过洞步兵时，点击 **视觉打符** 或按 **U** 切换本席开关。红蓝双方和混编阵容使用同一规则。哨兵当前只保存开关状态，不控制云台或发射。观战时可查看所选车辆的状态，只有驾驶员可以更改。离席、断线或重置时开关关闭。

客户端发送 `{"type":"vision","enabled":true}` 或将 `enabled` 设为 `false`。现场快照用 `cars[i].runeVision` 表示开关状态，跟踪器遥测仍在 `cars[i].drive.vision`。标准和重载样车没有此开关，**U** 仍用于队内状态图层。

## 只读显示数据

网页使用现有 `/ws` 的 `state` 消息。也可读 `GET /api/status`。两者来自同一房间快照，实时运行时相邻请求可能读到不同帧。示例仅列出相关字段。

```json
{"field":"uc","profile":"sample","t":0.0,"paused":false,"powerRune":{"panels":[true,false,true,false,false]}}
```

`panels` 的五个布尔值只表示灯光开关，两面共用。未启用显示时 `powerRune` 为空或缺省。观察窗开关仅保存在本页，没有控制消息或写入接口。数据从当前帧时间派生，不向录像写入额外状态。

## 显示范围与验证

三个 UC 显示网格都复用场内原有的双面风车，在浏览器中按材质拆分旋转部分，保留固定支架。LED 和转动节奏是教学演示效果，未经实物校准。观察窗开启时会增加一次局部渲染，软件渲染或原始高面数网格下帧率可能下降。物理接触、测距、车辆行为和计分保持原样。

测试需要本地 [UC 参考资产缓存](../fields/README.md)。浏览器测试另需 Python Playwright 和 Chromium。已安装 Google Chrome 时可在第二条命令后加 `--channel chrome`。

```sh
python -B -m unittest discover -s tests -p test_rune.py -v
python -B -m unittest discover -s tests -p test_cross_rune_vision.py -v
python -B -m tests.test_rune_browser
```

## 过洞步兵一键视觉识别与大能量机关跟踪（`cross` + `uc`）

在 RMUC 场地选择 **过洞步兵（`cross`）** 并入座后，大能量机关进入可交互变速旋转模式（$\omega(t) = 0.780\sin(1.884 t) + 1.305\text{ rad/s}$）：

- 点击右上角 **视觉打符** 或按快捷键 **U**（或发送 WS 消息 `{"type":"vision","enabled":true}`），一键开启车载模拟相机视觉识别（`arena/cross_vision.py`）。
- 视觉模块基于头端虚拟相机坐标系输出对齐 `crosstunnel-infantry` 契约（`CboardVisionTarget` / `InfantryAim`）的误差与连续电机目标，经 `PosturePlanner.apply_manual(absolute_aim=True)` 闭环驱动下位 `yaw` + `small pitch` 电机，并结合空气阻力弹道与旋转超前预测在锁定时自动触发供弹与发射。
- 弹丸命中当前待激活扇叶后实时累计 `hits`（`0..5`）与完整激活轮次 `activations`，再次按 **U** 或点击按钮立即平滑切回手动操控。
