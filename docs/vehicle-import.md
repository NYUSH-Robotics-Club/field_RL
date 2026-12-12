# 导入底盘运动定义

先用[轻型全向底盘示例](../profiles/import-example.json)验证。车辆配置决定仿真质量、悬挂和运动上限。选手自己的 C++ 控制器决定如何把输入映射成运动指令。需要换控制逻辑时，再按[电脑端指南](desktop.md)编译并加载本地 WebAssembly 模块。只修改底盘参数时可直接沿用键盘驾驶。

## 在场地中试车

1. 选择空闲驾驶席，停稳后打开场地菜单里的「本席车辆」，也可以从「控制程序 → 本席车辆」进入。
2. 选择 `profiles/import-example.json` 并应用。若要一起携带运动参数和控制程序，可使用包含车辆 JSON 和 WebAssembly 模块的 `.rmcar.json` 文件。
3. 先使用标准键盘按 W，核对速度。换用自己的控制程序后，程序输出按 m/s 和 rad/s 解释，再按当前底盘上限归一化并限幅。提高底盘上限不会自动提高程序写死的速度指令。
4. 各驾驶席可独立更换配置。新设置沿用当前车辆位置，原有速度和悬挂状态需要一段时间重新稳定。

## 运动参数

文件使用 UTF-8 JSON，所有参数放在同一个对象中。下表的范围是当前四轮仿真模型接受的输入范围，未做赛事合规判断。

| 字段 | 含义 | 允许范围 | 省略时 |
|---|---|---|---|
| `chassis_mass_kg` | 悬挂以上的质量，kg | 6–30 | 必填 |
| `spring_n_per_m` | 每个轮位的弹簧刚度，N/m | 1500–8000 | 必填 |
| `damping_ns_per_m` | 每个轮位的线性阻尼，N·s/m | 30–400 | 必填 |
| `name` | 界面显示名 | 1–24 个字符 | 自定义底盘 |
| `max_linear_mps` | 平移合速指令上限，m/s | 0.05–5 | 0.9 |
| `max_angular_radps` | 偏航角速度指令上限，rad/s | 0.05–12 | 1.2 |
| `linear_accel_mps2` | 单位时间内平移速度指令的最大变化量，m/s² | 0.1–20 | 3 |
| `angular_accel_radps2` | 单位时间内偏航角速度指令的最大变化量，rad/s² | 0.1–40 | 6 |
| `wheel_torque_nm` | 每轮驱动与制动扭矩绝对值上限，N·m | 0.1–6 | 2.5 |

名称允许汉字、英文字母、数字、内部空格及 `._·-`，开头必须为汉字、字母或数字。只接受表中字段。数值必须是有限的 JSON 数字。带引号的数、布尔值、脚本、文件路径等均不能用作数值。旧版三个必填参数齐全的底盘配置可直接解析。单角静态压缩量按车身重量除以四倍弹簧刚度估算，最多 30 mm。

## 验证样车

在平地用标准键盘操作，按住 W 时，示例车目标为 0.75 m/s。Shift + W 为 1.5 m/s。Shift + Q 为 2.4 rad/s。实际车速取决于路面、坡度、轮地接触和驱动力。平移指令按向量长度归一化，斜行时两轴共用同一个加速度预算。按下空格立即清零速度目标，样车随后由轮子制动。

轮位、轮径、车体外形、相机基准、轮胎接触模型和全向轮布局沿用原[四轮样车](../profiles/README.md)。四个轮位额外增加 2.2 kg，示例整车质量为 14.2 kg。此入口不解析 CAD、URDF、MJCF、底层驱动或整套实车固件。不同轮组或动力学结构需要另行建模。

## 离线核验

在项目根目录使用项目 Python 运行以下示例。它显示配置经校验、补全和序列化后的结果，并计算三个标准输入的运动目标。

```python
import json
from pathlib import Path
from arena.cart import parse_vehicle, drive_target

source = Path("profiles/import-example.json")
profile = parse_vehicle(json.loads(source.read_text(encoding="utf-8")))
print(profile.as_dict())
for keys in [(1, 0, 0, False), (1, 0, 0, True), (0, 0, 1, True)]:
    print(drive_target(*keys, profile))
```

在自定义 MuJoCo 建场代码中，应将同一份 `profile` 传给 `body(i, spawn, profile)` 和 `Cart(model, i, profile=profile)`。前者生成质量及悬挂几何，后者执行运动控制。

运行 `python -m unittest discover -s tests -p test_vehicle_pack.py -v` 可复测 JSON 兼容性、非法输入拒绝、平地双车独立驾驶、平移与转向加速限制以及单轮扭矩限制。测试不依赖显示器或实车设备。
