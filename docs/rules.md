# 2027 赛制时钟与 UL 3V3 控区练习

`arena/league.py` 与 [单局裁判](rmul-2027-rules.md) 共同结算比赛。本文保留独立控区接口和样车练习说明。下列页码均为中文手册 PDF 阅读器页码，比纸面页码大 1。采用 2026 年 10 月 15 日的 V1.0.0 版本。

| 场地 | 比赛阶段 | 本模块计算的内容 | 官方依据 |
| --- | ---: | --- | --- |
| UL 1V1 | 120 秒 | 时长、步兵裁判与判胜 | [RMUL 第 41 页](https://hz-rm-bbs-web-prod.oss-cn-hangzhou.aliyuncs.com/7d9d3af15fb94e9a9b29589a40dba80c1792049408959/RoboMaster%202027%20%E6%9C%BA%E7%94%B2%E5%A4%A7%E5%B8%88%E9%AB%98%E6%A0%A1%E8%81%94%E7%9B%9F%E8%B5%9B%E6%AF%94%E8%B5%9B%E8%A7%84%E5%88%99%E6%89%8B%E5%86%8C%20V1.0.0%EF%BC%8820261015%EF%BC%89.pdf#page=41) |
| UL 3V3 | 300 秒 | 时长、控区、经济、战亡与判胜 | [RMUL 第 17 页](https://hz-rm-bbs-web-prod.oss-cn-hangzhou.aliyuncs.com/7d9d3af15fb94e9a9b29589a40dba80c1792049408959/RoboMaster%202027%20%E6%9C%BA%E7%94%B2%E5%A4%A7%E5%B8%88%E9%AB%98%E6%A0%A1%E8%81%94%E7%9B%9F%E8%B5%9B%E6%AF%94%E8%B5%9B%E8%A7%84%E5%88%99%E6%89%8B%E5%86%8C%20V1.0.0%EF%BC%8820261015%EF%BC%89.pdf#page=17) |
| UC | 420 秒 | 时长 | [RMUC 第 13 页](https://hz-rm-bbs-web-prod.oss-cn-hangzhou.aliyuncs.com/451e5737ba5d4463909a3013456a4e551792055647969/RoboMaster%202027%20%E6%9C%BA%E7%94%B2%E5%A4%A7%E5%B8%88%E8%B6%85%E7%BA%A7%E5%AF%B9%E6%8A%97%E8%B5%9B%E6%AF%94%E8%B5%9B%E8%A7%84%E5%88%99%E6%89%8B%E5%86%8CV1.0.0%EF%BC%8820261015%EF%BC%89.pdf#page=13) |

## 三处控制区

官方[场地总图，图 3-4](https://hz-rm-bbs-web-prod.oss-cn-hangzhou.aliyuncs.com/7d9d3af15fb94e9a9b29589a40dba80c1792049408959/RoboMaster%202027%20%E6%9C%BA%E7%94%B2%E5%A4%A7%E5%B8%88%E9%AB%98%E6%A0%A1%E8%81%94%E7%9B%9F%E8%B5%9B%E6%AF%94%E8%B5%9B%E8%A7%84%E5%88%99%E6%89%8B%E5%86%8C%20V1.0.0%EF%BC%8820261015%EF%BC%89.pdf#page=24)及[控制区示意图，图 3-10](https://hz-rm-bbs-web-prod.oss-cn-hangzhou.aliyuncs.com/7d9d3af15fb94e9a9b29589a40dba80c1792049408959/RoboMaster%202027%20%E6%9C%BA%E7%94%B2%E5%A4%A7%E5%B8%88%E9%AB%98%E6%A0%A1%E8%81%94%E7%9B%9F%E8%B5%9B%E6%AF%94%E8%B5%9B%E8%A7%84%E5%88%99%E6%89%8B%E5%86%8C%20V1.0.0%EF%BC%8820261015%EF%BC%89.pdf#page=28)列出的控制区如下。两处高地均可由任意一方占领。旧版位于 (0, ±2.3) 的 A、B 练习圈没有官方控区依据，不参与判定。

| 区域 | 编号 | 场地中心坐标 x, y（米） | 宽 × 高（米） |
| --- | --- | --- | --- |
| 红方高地控制区 | `red_high` | −2.5, +0.8 | 1.2 × 1.2 |
| 中央控制区 | `center` | 0, 0 | 3.0 × 3.0 |
| 蓝方高地控制区 | `blue_high` | +2.5, −0.8 | 1.2 × 1.2 |

坐标与边长取自[场地模型](https://bbs.robomaster.com/article/1970956)的平台外沿，沿用 `arena/terrain.py` 的坐标系。程序用传入的车辆参考点是否位于矩形内（包含边界）估算激活状态。手册按场地交互事件判断激活，平台投影与有效激活范围可能不同。输入只应包含具备激活资格的机器人。

## 比赛模式

按 [§3.3.4.1，PDF 第 37 页](https://hz-rm-bbs-web-prod.oss-cn-hangzhou.aliyuncs.com/7d9d3af15fb94e9a9b29589a40dba80c1792049408959/RoboMaster%202027%20%E6%9C%BA%E7%94%B2%E5%A4%A7%E5%B8%88%E9%AB%98%E6%A0%A1%E8%81%94%E7%9B%9F%E8%B5%9B%E6%AF%94%E8%B5%9B%E8%A7%84%E5%88%99%E6%89%8B%E5%86%8C%20V1.0.0%EF%BC%8820261015%EF%BC%89.pdf#page=37) 和 [§3.3.5，PDF 第 38 页](https://hz-rm-bbs-web-prod.oss-cn-hangzhou.aliyuncs.com/7d9d3af15fb94e9a9b29589a40dba80c1792049408959/RoboMaster%202027%20%E6%9C%BA%E7%94%B2%E5%A4%A7%E5%B8%88%E9%AB%98%E6%A0%A1%E8%81%94%E7%9B%9F%E8%B5%9B%E6%AF%94%E8%B5%9B%E8%A7%84%E5%88%99%E6%89%8B%E5%86%8C%20V1.0.0%EF%BC%8820261015%EF%BC%89.pdf#page=38) 计算每处控制区的进度。

- 比赛开始即生效。三处初始均为中立，双方进度各为 0，上限为 5。达到 5 取得控制权，之后即使进度下降，仍要降至 0 才失去控制权。
- 只有一方激活时，先让对方进度每秒减 1。若该秒开始时对方进度已为 0，己方进度每秒加 1。同队多车同时激活不会叠加速度。
- 两方同时激活时，暂停进度变化，维持已有归属。已取得控制权的一方仍可使对方扣减控制度。
- 双方均未激活时，已被控制的区域每秒将双方进度各减 1，下限为 0。按条文对非中立区域的限定，中立区域保留尚未完成的进度。
- 离区有 2 秒激活保留时间。仿真从最后一次区内采样起计时，在恰好 2 秒的采样点仍视为有效，之后首个采样点失效。

按 [§3.3.4.2，PDF 第 38 页](https://hz-rm-bbs-web-prod.oss-cn-hangzhou.aliyuncs.com/7d9d3af15fb94e9a9b29589a40dba80c1792049408959/RoboMaster%202027%20%E6%9C%BA%E7%94%B2%E5%A4%A7%E5%B8%88%E9%AB%98%E6%A0%A1%E8%81%94%E7%9B%9F%E8%B5%9B%E6%AF%94%E8%B5%9B%E8%A7%84%E5%88%99%E6%89%8B%E5%86%8C%20V1.0.0%EF%BC%8820261015%EF%BC%89.pdf#page=38) 和 [§3.3.7，PDF 第 39 页](https://hz-rm-bbs-web-prod.oss-cn-hangzhou.aliyuncs.com/7d9d3af15fb94e9a9b29589a40dba80c1792049408959/RoboMaster%202027%20%E6%9C%BA%E7%94%B2%E5%A4%A7%E5%B8%88%E9%AB%98%E6%A0%A1%E8%81%94%E7%9B%9F%E8%B5%9B%E6%AF%94%E8%B5%9B%E8%A7%84%E5%88%99%E6%89%8B%E5%86%8C%20V1.0.0%EF%BC%8820261015%EF%BC%89.pdf#page=39)，双方初始控制度各 600，每控制一处满一秒，对方控制度扣 1。同一秒内的多处扣减同时结算。若一方归零，立即停止并由另一方获胜。时间耗尽时比较双方剩余控制度。

**结算约定**　手册未指定整秒内的处理次序。仿真先结算刚过去一秒的控制权，再改变占领进度。连续单方激活时，第 5 秒取得控制权，第 6 秒首次扣减。失去控制权的当秒仍结算刚持有的一秒。每秒依据该秒结尾的激活状态更新进度，不计算秒内占用比例。

**接口范围**　仅向 `League.step` 传入位置时，`League.winner` 只能比较控制度。完整单局由 `World` 接入战亡和分差增益，使用 `World.result` 结算判胜依据，快照的 `resultReason` 可用于录像。UL 1V1 与 UC 无控制区。含过洞步兵或哨兵的阵容全场使用 UL 专用裁判，包括混编中的样车席位。全场只有样车时没有生命值与经济裁判。

## 自由训练与调用方式

`League("ul3", free=True)` 无限时运行，保留同样的占领、争夺和离区过程。每处实际持有满一秒，己方 `held_seconds` 增加 1。例如连续持有两处 10 秒会累计 20 秒。该统计只供训练参考。训练中 `scores` 为空，`finished` 始终为假，`winner` 始终为 `None`。

- `observe(positions, time_s)` 用本局已运行的仿真秒数按时间顺序采样。可每 20 毫秒调用一次，实时更新 `active`，不会反复结算。暂停时仿真时钟也应停止。
- `step(positions)` 每过一整秒调用一次，在下一个采样周期开始前完成。它补采整秒位置并结算一次。若仅以 1 Hz 调用，两个整秒之间短暂入区可能漏记。
- 两个接口均接受 `[(team, x, y), ...]`，位置单位为米，阵营用 `red`、`blue` 或对应的整数 0、1。新一局创建新的 `League` 实例。

在项目目录执行 `python -m unittest discover -s tests -p 'test_league.py' -v` 可复核进度、短暂入区、控制度、结算和无限训练。
