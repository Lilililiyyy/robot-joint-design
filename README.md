# Robot Joint Design

[中文](README.md) · [English](README.en.md)

[![Python](https://img.shields.io/badge/Python-3.10%2B-3776ab?logo=python&logoColor=white)](https://www.python.org/) [![License](https://img.shields.io/badge/License-AGPL--3.0--only-blue.svg)](LICENSE) [![Version](https://img.shields.io/badge/version-0.8.2-blue)](#版本更新记录)

用于机器人关节模组的 Python 设计计算工具，面向固定内齿圈、太阳轮输入、行星架输出的单级直齿 NGW 行星传动。

## 目录

- [设计能力](#设计能力)
- [安装与使用](#安装与使用)
- [相关文档](#相关文档)
- [工程案例应用验证](#工程案例应用验证)
- [更新与计划](#更新与计划)
- [开源许可证](#开源许可证)

## 设计能力

| 设计任务 | 可获得的结果 |
| --- | --- |
| 从需求选型 | 根据速比、任务载荷和安装空间筛选齿数、模数、行星数和齿宽，输出候选排名和可复算输入。 |
| 校核齿轮与支承 | 计算逐行星分载、内外两副承载齿面接触（LTCA）、传动误差、刚度、接触压力及齿根强度。用行星架、销和轴承座柔度复算错位与反力。 |
| 校核整机关节 | 评估电机转矩和转速、再生母线、精度、温升和疲劳。比较有限装配情景的约束裕量，并定位危险工况。 |
| 处理台架数据与工程输出 | 用双向扭矩–角度试次标定刚度并做独立试次留验。导出报告、计算数据、图表及参数级 CAD 尺寸和 BOM。 |

> [!NOTE]
> 关节模型采用零变位直齿、小变形、线弹性及准静态假设。具体模组的结构、制造和性能验收需要相应的工程校核与样机试验。[工程边界](docs/design_review.md)

## 安装与使用

需要 Python 3.10 或更新版本。克隆仓库后，在项目根目录安装。

```bash
python -m pip install -e .
```

**已有齿数和结构参数**。运行 DFKI 摆台需求驱动的 6∶1 算例，在 `output/pendulum/` 查看 `report.md` 和 `summary.json`。

```bash
python -m robot_joint examples/dfki_pendulum_case.json --output output/pendulum
```

**从速比、载荷和空间开始**。运行 MN8014 选型算例，在 `output/mn8014_design/` 查看候选表 `candidates.csv`、选型摘要 `selection.json` 和入选方案输入 `selected_input.json`。

```bash
robot-joint-design examples/mn8014_design_requirements.json --output output/mn8014_design
```

如需输出摆台算例的性能图，安装 `python -m pip install -e ".[plots]"`，并在摆台命令末尾加 `--plots`。自定义输入和 Python 调用见 [API 与 SI 单位](docs/api.md)。

## 相关文档

| 用途 | 相关文档 |
| --- | --- |
| 入门与使用 | [文档索引](docs/index.md) · [实际关节设计流程](docs/practical_workflow.md) · [API、数据契约与 SI 单位](docs/api.md) |
| 模型与判据 | [模型与公式](docs/model.md) · [设计准则与工程边界](docs/design_review.md) · [图表说明](docs/figures.md) |
| 工程案例 | [DFKI 摆台再设计](docs/examples.md) · [MN8014 需求选型](docs/requirements_design.md) · [双齿宽结构](docs/mn8014_structure.md) · [装配与轴承座](docs/mn8014_assembly.md) · [尺寸验收](docs/mn8014_as_built.md) |
| 专项校核 | [齿面接触](docs/contact_patterns.md) · [行星销与轴承](docs/planet_support.md) · [再生母线](docs/dc_bus.md) · [设计裕量与有限情景](docs/design_envelope.md) |
| 台架数据与对标 | [扭转标定](docs/torsion_calibration.md) · [整试次留验](docs/torsion_trials.md) · [MASTA 数值对标](docs/validation.md) · [COMPAct 样机对标](docs/compact_sspg.md) · [公开样机索引](docs/reference_cases.md) |
| 维护与来源 | [完整版本记录](docs/changelog.md#版本更新记录) · [后续计划](docs/roadmap.md#后续计划) · [许可证](LICENSE) · [第三方来源与依赖](THIRD_PARTY_NOTICES.md) |

## 工程案例应用验证

| 验证模块 | [C01 DFKI 摆台再设计](#c01) | [C02 MN8014 设计与验收](#c02) | [C03 18/77 斜齿轮副（MASTA）](#c03) | [C04 COMPAct SSPG](#c04) |
| --- | :---: | :---: | :---: | :---: |
| 名义几何 | ✅ | ✅ | ✅ | ✅ |
| 需求选型 | 🟡 | ✅ | — | — |
| 行星分载 | ✅ | ✅ | — | ✅ |
| 承载齿面接触（LTCA） | ✅ | ✅ | ✅ | ✅ |
| 齿轮强度 | ✅ | 🟡 | ✅ | 🟡 |
| 支承与轴承 | ✅ | ✅ | — | 🟡 |
| 结构柔度回填 | ✅ | ✅ | — | ✅ |
| 尺寸链与尺寸验收 | 🟡 | ✅ | — | 🟡 |
| 机电与温升 | ✅ | ✅ | — | 🟡 |
| 再生母线 | ✅ | 🟡 | — | 🟡 |
| 疲劳损伤 | ✅ | 🟡 | — | 🟡 |
| 扭转与回差台架复算 | 🟡 | 🟡 | — | ✅ |
| 稳态功率台架复算 | 🟡 | 🟡 | — | ✅ |

✅ 已有计算、校核或台架数据复算结果，具体判据与结果见各案例。🟡 模块已支持，案例所需输入或对照数据待补。— 超出该案例的适用范围。❌ 案例需要该模块，但当前内核尚未支持。

<a name="c01"></a>
<a name="dfki-摆台需求再设计"></a>

### C01 DFKI 摆台再设计

以公开摆台的 0.676 kg 运动部件和 0.5 m 摆长为出发点，建立 ±60°、周期 1.8 s 的往返任务。三行星齿组为 20/40/100 齿、模数 0.5 mm、有效齿宽 5 mm。34 个代表工况的峰值输出扭矩为 4.857 N·m。模型据此计算行星分载、两对齿面接触、输出精度、驱动与周期温升。[需求、布局和计算输入](docs/examples.md)

| 计算核对 | 本项目结果 |
| --- | --- |
| 工况与判据 | 34 个运动工况全部收敛，14 项已配置的数值判据通过 |
| 最大均载系数与局部峰压 | 1.844 与 827.2 MPa |

![DFKI 摆台 6∶1 关节的行星传动布置](examples/results/dfki_pendulum/zh/01_design.png)

下图给出整齿通过程中太阳轮、行星轮和内齿圈齿面上的最大局部压力分布。可沿齿宽和齿廓定位高压区，再在危险工况核对瞬时接触带。[接触压力坐标与工况](docs/contact_patterns.md)

![DFKI 算例两对啮合齿面的齿宽和齿廓峰压](examples/results/contact_patterns/zh/01_contact_overview.png)

| 测试项目 | 工程比较与结果 | 详情 |
| --- | --- | --- |
| 机电、热、疲劳与候选取舍 | 检查转矩–转速、精度、周期温升及给定应力谱损伤，在相同运动任务下比较候选方案。 | [机电与温升](docs/examples.md#6-电机制动器与周期温升) · [疲劳](docs/examples.md#7-疲劳演示应力输入到损伤的完整流程) · [候选比较](docs/examples.md#8-同一任务下比较设计方案) |
| 行星销与轴承 | 比较简支销在相同载荷下的静应力与挠度，再纳入行星轴承静安全和基本寿命筛查。 | [行星支承算例](docs/planet_support.md) |
| 销几何反馈 | 所有行星销从 6 mm 减到 4 mm 后，最小输出刚度由 23,413 降至 17,644 N·m/rad，低于本例 20,000 N·m/rad 限值。 | [销尺寸反馈结果](examples/results/pin_stiffness_feedback/report.md) |
| 支承柔度回填 | 将凝聚刚度的参考点由输出端移到相距 12 mm 的轴承中点，34 个工况的输出端位移、转角和弹性能在浮点精度内一致。 | [逐工况复算](benchmarks/results/case_coverage_supplement.json) |
| 再生母线 | 在 36 V 起始电压和无外部吸收的假设下，470 µF 和 4700 µF 的峰值电压分别为 83.624 V 和 43.194 V。 | [电容与吸收方案](docs/dc_bus.md#案例新增设计假设及结果) |
| 集成校核 | 同时接入行星销、行星轴承、母线、齿面接触和热模型，获得 827.188 MPa 局部峰压和 28.94 °C 电机最高温度。 | [集成计算报告](examples/results/integrated_design/report.md) |
| 装配变化与设计裕量 | 路径偏差情景的最大均载系数为 2.775，组合情景的最小输出刚度为 11,146 N·m/rad，均超出相应判据。 | [情景与裕量报告](examples/results/design_envelope/report.md) |

再设计的需求选型与尺寸验收待补独立的电机与支承包络、公差和实装尺寸。台架对标需要该再设计总成的扭转、回差与稳态功率记录。

<a name="c02"></a>
<a name="mn8014-从需求到结构与验收"></a>

### C02 MN8014 设计与验收

选型先在给定速比、载荷和空间下枚举齿组，再检查根切、相邻行星间距、齿孔壁厚及包络。16 mm 齿宽的方案在初步选型中入选，随后依据行星架和轴承座布置建立结构柔度模型。[候选筛选与工程输出](docs/requirements_design.md)

| 设计环节 | 本项目结果 |
| --- | --- |
| 需求与候选 | 7.2∶1、峰值 18 N·m、φ112 × 73 mm 包络。枚举 288 个候选，完整校核 7 个 |
| 初步选型 | 25/65/155 齿、三行星、模数 0.5 mm、齿宽 16 mm |
| 深化与验收 | 20 mm 方案完成尺寸链校核。三组合成记录分别为通过、局部超限和待复测，通过组完成四工况复算 |
| 电机端回馈 | 20 mm 名义方案回驱段峰值电功率为 5.52 W，四段任务合计回馈 3.59 J。[逐工况复算](benchmarks/results/case_coverage_supplement.json) |

![MN8014 需求选型的布局及齿面和结构裕量](examples/results/mn8014_design/design_zh.png)

在相同载荷谱与结构校核方法下，16 mm 和 20 mm 齿宽方案的齿面峰压分别为 61.64 MPa 和 56.29 MPa，20 mm 方案满足该轮 60 MPa 限值。图中可同时查看结构布置、错位和压力变化。[双齿宽结构对照](docs/mn8014_structure.md)

![MN8014 双齿宽方案的布局、错位和齿面压力](examples/results/mn8014_structure/comparison_zh.png)

20 mm 方案继续检查轴向尺寸链与热变形。最坏轴向总长为 72.549 mm，电机端最小间隙为 0.362 mm。三组合成尺寸记录检验了通过、超限和待复测逻辑，验收通过组回填原四工况后得到 56.392 MPa 的齿面峰压。[装配计算](docs/mn8014_assembly.md) · [验收模板与复算结果](docs/mn8014_as_built.md)

![MN8014 装配轴向尺寸链、轴承座柔度与峰压](examples/results/mn8014_assembly/assembly_zh.png)

母线电压待补供电限值、母线电容和回馈吸收能力。齿轮强度与疲劳待补材料许用值、评级因子、热点应力谱及 S–N 数据。扭转、回差与稳态功率待补样机记录。

<a name="c03"></a>
<a name="对标结果"></a>

### C03 18/77 斜齿轮副（MASTA）

| 指标 | MASTA 参考值 | 本项目复算值 |
| --- | ---: | ---: |
| 平均法向传动误差 / μm | 1.106704585 | 1.106704539 |
| 平均法向切线刚度 / (N/μm) | 220.932698401 | 220.932698268 |
| 整齿通过程显示峰压 / MPa | 186.522329 | 186.524300 |

使用已保存的 MASTA 结果。26 项共有几何与强度字段通过比对。两套结果在相同网格的 840 个有效点上比较，峰压平均绝对差为 0.04064 MPa。[工况、误差和数据清单](docs/validation.md)

![MASTA 单副软件对标的通过程接触压力与差值分布](benchmarks/results/zh/02_contact_pressure.png)

<details>
<summary>复算单副软件对标</summary>

接触压力图需安装 `.[plots]`。

```bash
python -m examples.run_benchmarks --output output/benchmarks
python -m examples.benchmark_contact --language en --output output/contact_benchmark
```

</details>

<a name="c04"></a>
<a name="公开实物案例"></a>
<a name="compact-sspg"></a>
<a name="双向扭转标定与整试次复核"></a>

### C04 COMPAct SSPG

| 验证项 | 参照或工况 | 本项目结果 |
| --- | --- | --- |
| 齿组与几何 | 公开 CAD 为 25/65/155 齿、三行星、模数 0.5 mm、压力角 20°，行星轮 STL 轴向宽度约 22.13 mm | 速比 7.2∶1，行星销分布圆直径 45.000 mm，与 CAD 一致 |
| 分载与齿面接触 | 取与台架相同的 10 个扭矩点 | 完成名义承载计算，最大力矩残差为 1.78×10⁻¹⁵ N·m，最大路径残差为 1.63 nm |
| 空载回差 | 6,492 点双编码器记录 | 折算至输出侧为 0.5906°，和原回差列逐点一致 |
| 输出扭转刚度 | 台架正／反向为 251.2／276.6 N·m/rad | 名义模型两向均为 11,182.6 N·m/rad，明显高于台架值 |
| 等效扭转柔度回填 | 拟合 ±2、±10、±20 N·m，留出同次扫描的 ±5、±15 N·m | 回填附加等效刚度 207.8 N·m/rad，四个留出点角度 RMSE 从 0.0623 降至 0.0131 rad。[留出点结果](benchmarks/results/case_coverage_supplement.json) |
| 扭转扫描四分支 | 正反向加载与卸载，拟合窗口 2–18 N·m | 正向加载／卸载为 166.2／489.5 N·m/rad，反向为 187.4／460.8 N·m/rad |
| 稳态功率 | 90 个工况，1–18 N·m、10–50 r/min | 指令基准功率比 51.2%–79.8%，电到机械功率比 9.8%–48.4% |
| 功率比留出检验 | 40 个留出工况 | 固定比值的均方根误差为 7.49 个百分点，同转速相邻扭矩插值为 5.02 个百分点 |

![COMPAct 台架回差、扭转模型与稳态功率工况](benchmarks/results/compact_sspg/benchmark_zh.png)

![COMPAct 整次扭转扫描的四条承载分支](benchmarks/results/compact_torsion_trial/trial_zh.png)

台架按输出侧等效扭矩指令对照。公开数据含一次扭转扫描，仍需独立重复试次与夹具柔度数据来检验名义模型。夹具修正和独立留验的方法另有合成基准。[样机论文](https://arxiv.org/html/2510.07197v2) · [CAD 与原始数据](benchmarks/reference/compact_sspg/source.json) · [样机复算与命令](docs/compact_sspg.md) · [整试次复核](docs/torsion_trials.md) · [标定方法与合成留验](docs/torsion_calibration.md)

支承与尺寸验收待补轴承额定载荷、安装条件、公差及实装尺寸。齿轮强度与疲劳需要打印件许用值、评级因子、S–N 数据和服役载荷谱。机电温升与母线试验还需损耗、热参数及回馈供电数据。

<details>
<summary>复算 COMPAct 台架对标</summary>

```bash
python -m examples.compact_sspg_benchmark --fetch --source-dir output/compact_source --output output/compact_result
```

</details>

<details>
<summary>复算案例补充校核</summary>

```bash
python -m examples.check_case_coverage --output output/case_coverage_supplement.json
```

</details>

<a name="版本更新记录"></a>
<a name="后续计划"></a>

## 更新与计划

| 类型 | 版本或方向 | 内容 |
| --- | --- | --- |
| 版本更新 | **0.8.2** | 增加 20 mm 样件的实装尺寸验收、实测模板和四工况回填。提供通过、局部超限和待复测三组合成案例。[尺寸验收与复算](docs/mn8014_as_built.md) |
| 版本更新 | **0.8.1** | 增加含温升的轴向装配闭合、共用端盖座筒柔度和公差角点回填。[装配与轴承座复算](docs/mn8014_assembly.md) |
| 版本更新 | **0.8.0** | 支持从速比、任务和包络生成并筛选行星方案。MN8014 案例涵盖双齿宽布局、逐行星错位回填和网格加密校核。[需求驱动选型](docs/requirements_design.md) · [双齿宽结构](docs/mn8014_structure.md) |
| 版本更新 | **0.7.1** | 增加整次扭转记录的 CSV 映射、台架边界、加载／卸载四分支和独立试次复核，并用公开样机原始记录复算。 |
| 版本更新 | **0.7.0** | 加入 7.2∶1 实物关节对标、固定版本数据复算和中英图。用样机残差及整工况留出结果确定结构柔度与效率模型的开发顺序。 |
| 版本更新 | **0.6.0** | 增加双向扭转标定、独立试次留验及同载荷模型对照。提供可编辑 CSV 和蓝红色双语复算图。 |
| 版本更新 | **0.5.0** | 增加约束裕量、危险工况/构件定位及有限装配/支承情景复算。必需校核缺失时阻止情景通过，补充真实模组输入与实施流程。 |
| 版本更新 | **0.4.0** | 增加销几何/材料刚度的显式来源选项，接入分载与最终齿面、销、轴承校核。新增可复算尺寸比较及逐销来源记录，兼容原显式刚度路径。 |
| 版本更新 | **0.3.3** | 统一接触压力色阶与图表样式，补充版本徽章、双语更新记录和后续计划。 |
| 版本更新 | **0.3.2** | 完善独立项目说明，精简公开展示，集中呈现设计功能与正式结果。 |
| 版本更新 | **0.3.1** | 完善整齿通过程与瞬时接触图，增加单副接触压力结果对标。 |
| 版本更新 | **0.3.0** | 加入行星销、行星轴承及再生母线校核，并接入集成设计流程。 |
| 版本更新 | **0.2.0** | 增加设计约束、校核覆盖、标准强度对标和论文式双语图表。 |
| 版本更新 | **0.1.2** | 修正 DFKI 案例复算的跨平台浮点容差，补充回归检查。 |
| 版本更新 | **0.1.1** | 增加 DFKI 摆台需求驱动的设计案例和配图，加入英文 README、模型说明与 API 文档。 |
| 版本更新 | **0.1.0** | 建立NGW传动、支承、机电、精度、疲劳、热及参数级工程输出。 |
| 计划 | 下一阶段 | 补齐独立扭转试次，校准结构柔度、效率和热模型，扩展修形、装配与服役校核。[详细计划](docs/roadmap.md#后续计划) |

[完整版本记录](docs/changelog.md#版本更新记录)

## 开源许可证

本项目按 **AGPL-3.0-only** 发布。依赖和公开对标数据的来源及适用许可证见第三方说明。[完整许可证](LICENSE) · [第三方来源与依赖](THIRD_PARTY_NOTICES.md)
