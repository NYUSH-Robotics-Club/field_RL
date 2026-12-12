# 过洞底盘的质量依据

[材料与电机参数](../profiles/cross-materials.json) 对应 `车架.STEP`，文件的 SHA-256 记录在配置的 `cad.sha256`。参数供底盘质量预算使用。装配数量来自图纸，型号和材料对应关系仍有假设，未做实车称重。

## 行走部件

从车架根装配沿 STEP 的 `NEXT_ASSEMBLY_USAGE_OCCURRENCE` 关系展开，有四个轮组。每个轮组在「全向轮带减速箱」下引用一个「新3508减速箱」。四处引用同一零件定义，要按四个装配实例计数。

| 参考件 | 单件标称质量 | 图纸证据与预算处理 |
| --- | ---: | --- |
| [RoboMaster M3508 P19](https://www.robomaster.com/zh-CN/products/components/general/M3508) | 365 g | 「新3508减速箱」仅能从名字推定系列。每轮暂用标准减速电机整件质量，四轮共 **1.460 kg**。 |
| [RoboMaster M2006 P36](https://www.robomaster.com/zh-CN/products/components/general/M2006) | 90 g | 轮组外有一个同型号名称的实例。四轮小计不含该件，若独立列入底盘预算，只计一次。 |
| [C620](https://www.robomaster.com/zh-CN/products/components/general/M3508) 与 [C610](https://www.robomaster.com/zh-CN/products/components/general/M2006) | 35 g 与 17 g | 厂商单列电调质量。图纸未确认安装数量，不能按电机数自动添加。 |

用 OCCT 复核「新3508减速箱」的 STEP 实体，局部包围盒约为 78.96 × 78.96 × 67.85 mm，与[原厂标准电机](https://www.robomaster.com/zh-CN/products/components/general/M3508)的直径 42 mm、总长 98 mm 存在差异。365 g 是替代值。改装件的实际质量误差未知。原厂减速电机的标称质量已包含原配减速器，采用整件替代值后应跳过同一组件的实体估重。独立轮体和外部安装件仍需单列。引用页面未列出质量公差，配置中的 `null` 表示未知。

## 结构件

图纸中「轮组安装铝梁」有四件，「车底碳板」有一件。名称能提示材料类别，具体牌号和铺层未知。主梁三件、短主梁两件暂按铝件估计。其余未注明材料的安装板、连接件应在质量清单中注明各自假设。此次 STEP 检索未见 `MATERIAL_DESIGNATION`、`MATERIAL_PROPERTY`、`MASS_MEASURE` 或 `DENSITY_MEASURE` 实体。

| 类别 | 默认密度 | 等体积换材比较 | 数据出处 |
| --- | ---: | ---: | --- |
| 铝合金 | 2700 kg/m³ | 2700 至 2800 kg/m³ | Kaiser Aluminum 板材数据表第 2 页，20 °C 下 [6061](https://online.kaiseraluminum.com/depot/PublicProductInformation/Document/1015/Kaiser_Aluminum_6061_Sheet_Coil_and_Plate.pdf#page=2) 为 2.70 Mg/m³，[7075](https://online.kaiseraluminum.com/depot/PublicProductInformation/Document/1017/Kaiser_Aluminum_7075_Sheet_Coil_and_Plate.pdf#page=2) 为 2.80 Mg/m³。 |
| 碳纤维复合板 | 1550 kg/m³ | 1440 至 1610 kg/m³ | [DragonPlate 成品板密度表](https://dragonplate.com/solid-carbon-fiber-sheets-plates)中 Uni Prepreg 为 1.55 g/cm³。对照 EconomyPlate 和 Twill/Uni Prepreg，分别为 1.44 和 1.61 g/cm³。 |

采用扣除孔槽和中空部分后的封闭实体净体积。若体积单位为 mm³，单件质量为 `质量(kg) = 净体积(mm³) × 10⁻⁹ × 密度(kg/m³)`。开放曲面及包围盒不能直接给出材料体积。只对尚未按装配实例展开的数据再乘数量。

例如净体积为 100 000 mm³ 时，铝件按默认值为 270 g，按 7075 为 280 g。碳板按默认值为 155 g，换成两种对照板后分别为 144 g 和 161 g。这些差值只描述等体积换材的影响，不能用作制造公差、置信区间或整车质量误差上限。它们也没有计入缺失零件、改装、材料误判及几何简化造成的偏差。
