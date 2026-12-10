# 公开机器人关节设计案例 · Public Robot Joint Designs

[项目首页](../../README.md) · [Project home](../../README.en.md)

下表汇总六个有实物样机和公开试验的机器人关节设计案例。点击案例名可查看传动路径、关键零件、装配依据和台架条件。速比取幅值，齿数按太阳轮 / 行星轮 / 内齿圈排列。

The table covers six robot joint design cases with physical prototypes and published tests. Each entry links to the mechanism, key components, build references, and test conditions. Ratios are magnitudes. Planetary tooth counts are listed as sun / planet / ring.

## 案例表 · Case comparison

| 案例 / Case | 传动结构 / Transmission | 公开设计参数 / Published design inputs | 验证依据 / Test evidence |
|---|---|---|---|
| [COMPAct SSPG](#compact-sspg) | 单级 NGW 行星 / Single-stage planetary, 7.2∶1 | 25/65/155 齿、三行星、模数 0.5 mm / 25/65/155 teeth, three planets, 0.5 mm module | 双编码器回差、锁止扭转和 90 个稳态功率工况 / Dual-encoder backlash, locked-output torsion, and 90 steady-state power points |
| [MIT Mini Cheetah](#mit-mini-cheetah) | 单级 NGW 行星 / Single-stage planetary, 6∶1 | 20/40/100 齿、三行星、模数 0.5 mm / 20/40/100 teeth, three planets, 0.5 mm module | 静态扭矩标定与动态测功 / Static torque calibration and dynamometer data |
| [Modified OpenTorque](#modified-opentorque) | 单级 NGW 行星 / Single-stage planetary, 8∶1 | 9/27/63 齿、三行星、模数 1.5 mm / 9/27/63 teeth, three planets, 1.5 mm module | 刚度、热影响及最高 19.6 N·m 的往复耐久工况 / Stiffness, thermal effects, and reciprocating endurance at up to 19.6 N·m |
| [ODRI Solo8](#odri-solo8) | 两级同步带 / Two-stage timing belt, 9∶1 | 每级 10/30 齿，AT3 带 / 10/30 teeth per stage, AT3 belts | 整腿阻抗与足端力实测 / Leg impedance and foot-force measurements |
| [Twente Cycloidal](#twente-cycloidal) | 针轮式与无针轮式摆线 / Pinwheel and non-pinwheel cycloidal, 11∶1 | 偏心距 2.025 mm、6 枚输出销 / 2.025 mm eccentricity, six output pins | 同台架比较传动误差、游隙、摩擦和刚度 / Common-rig comparison of transmission error, play, friction, and stiffness |
| [ETH ANYdrive V1](#eth-anydrive-v1) | 应变波减速器与串联扭转弹簧 / Strain-wave reducer and series torsion spring | 48 V，输出角度与弹簧挠转测量 / 48 V, output angle and spring deflection sensing | 多幅值闭环扭矩带宽与阶跃响应 / Closed-loop torque bandwidth at multiple amplitudes and step response |

## 详细设计 · Design details

### COMPAct SSPG

**结构与几何。** MN8014 无刷电机驱动太阳轮，内齿圈固定，三行星将动力传至输出行星架。公开 CAD 定义 25/65/155 齿、0.5 mm 模数和 20° 压力角，行星销分布圆直径为 45 mm。本项目从行星轮模型读取的轴向宽度约为 22.13 mm，复算时将其作为名义齿宽。方程文件、零件模型和台架记录可按同一固定提交追溯。 [论文](https://arxiv.org/html/2510.07197v2) · [CAD 参数](https://github.com/singhaman1750/COMPAct/blob/a328689a2799f959efeab0588ea17ef347c4774c/CADs/SSPG/Equation_Files/MN8014/sspg_equations_7.2_7.3.txt) · [数据清单](../../benchmarks/reference/compact_sspg/source.json)

**台架与复算。** 本项目统一两只编码器的方向，将电机角度折到输出侧，得到约 0.5906° 空载回差。锁止输出后，按输出侧等效扭矩指令在两个方向各取五点拟合，得到约 251 和 277 N·m/rad。稳态功率记录覆盖 1–18 N·m 和 10–50 r/min，并可用指令功率或实测电输入分别作分母。总成扭转曲线可用于评估等效柔度，验证逐行星载荷或齿面接触仍需直接测量。 [复算方法与结果](../../docs/compact_sspg.md)

**Layout and geometry.** An MN8014 brushless motor drives the sun. Three planets transmit power to the output carrier inside a fixed ring. The public CAD specifies 25/65/155 teeth, a 0.5 mm module, a 20° pressure angle, and a 45 mm planet-pin pitch circle. This project reads an axial planet gear width of approximately 22.13 mm from the model and uses it as nominal face width. The equation file, part models, and bench records trace to the same pinned revision. [Paper](https://arxiv.org/html/2510.07197v2) · [CAD parameters](https://github.com/singhaman1750/COMPAct/blob/a328689a2799f959efeab0588ea17ef347c4774c/CADs/SSPG/Equation_Files/MN8014/sspg_equations_7.2_7.3.txt) · [Data manifest](../../benchmarks/reference/compact_sspg/source.json)

**Bench test and replay.** This project's replay aligns encoder signs and refers motor angle to the output, giving about 0.5906° of unloaded backlash. For the locked-output sweep, a five-point fit in each direction based on output-equivalent commanded torque gives roughly 251 and 277 N·m/rad. Steady-state records span 1–18 N·m and 10–50 rpm. The replay reports power ratios with commanded power and recorded electrical input as separate denominators. Assembly torsion data support a lumped compliance estimate. Planet load sharing and tooth contact require direct measurements. [Replay method and results](../../docs/compact_sspg.en.md)

### MIT Mini Cheetah

**结构与装配。** Benjamin Katz 的模块为固定内齿圈、太阳轮输入、行星架输出。太阳轮压装于电机转子，内齿圈压装于前壳体，直径 4 mm 的硬化销与 HK0408 滚针轴承支承行星轮。齿组采用 20/40/100 齿、0.5 mm 模数、20° 压力角。原零件型号的目录名义齿宽分别为 8/5/5 mm，装配后的有效重叠宽度仍需量测。论文所列模块约为 Ø96 × 40 mm、480 g。 [学位论文 §2.2.2](https://dspace.mit.edu/handle/1721.1/118671) · [太阳轮目录](https://my.misumi-ec.com/pdf/fa/2015/p1_1539_001.pdf#page=1) · [行星轮目录](https://us.misumi-ec.com/pdf/fa/2019/2019_US_1496_003.pdf#page=1) · [内齿圈目录](https://catalog.khkgears.us/item/internal-gears/steel-internal-gears-si/si0-5-100)

**台架与复算入口。** 17 N·m 是作者给出的最大输出规格。带减速器的动态试验受测功台限制，最高测试扭矩为 11 N·m。作者公布了含扭矩、转速、直流电压和电流的原始记录，可用于单独复算电到机械功率。该齿组可作为第二套单级 NGW 名义几何，逐行星分载仍需补充销及轴承座柔度、制造偏差和装配间隙。 [学位论文 §2.5](https://dspace.mit.edu/handle/1721.1/118671) · [作者台架数据](https://github.com/bgkatz/actuator)

**Layout and assembly.** Benjamin Katz's module uses a fixed ring, sun input, and carrier output. The sun is press-fitted into the rotor and the ring into the front housing. Hardened 4 mm pins and HK0408 needle roller bearings support the planets. The 20/40/100-tooth gearset uses a 0.5 mm module and a 20° pressure angle. The catalog face widths for the specified parts are 8/5/5 mm. Effective overlap needs an assembly measurement. The thesis specification is approximately Ø96 × 40 mm and 480 g. [Thesis §2.2.2](https://dspace.mit.edu/handle/1721.1/118671) · [Sun catalog](https://my.misumi-ec.com/pdf/fa/2015/p1_1539_001.pdf#page=1) · [Planet catalog](https://us.misumi-ec.com/pdf/fa/2019/2019_US_1496_003.pdf#page=1) · [Ring catalog](https://catalog.khkgears.us/item/internal-gears/steel-internal-gears-si/si0-5-100)

**Bench test and replay inputs.** The author specifies 17 N·m maximum output torque. The dynamometer limited geared dynamic testing to 11 N·m. The published raw records include torque, speed, DC voltage, and current, which allow an independent replay of electrical-to-mechanical power conversion. The gearset provides a second nominal NGW geometry. Planet load sharing needs pin and bearing-seat compliance, manufacturing deviations, and assembled clearances. [Thesis §2.5](https://dspace.mit.edu/handle/1721.1/118671) · [Author's bench data](https://github.com/bgkatz/actuator)

### Modified OpenTorque

**改型结构。** Yoshida 等制作的台架样机从 OpenTorque 改型而来，48 V X8318S 无刷电机经法兰驱动太阳轮，内齿圈固定，行星架输出。直齿齿组为 9/27/63 齿、三行星、模数 1.5 mm、压力角 20°。输出端采用一对深沟球轴承，每颗行星采用一对球轴承。作者给出的总成外廓为 Ø114 × 116.5 mm、质量为 1.381 kg。论文提供改型爆炸图，上游仓库提供原版 STEP 和物料表。复建改型齿廓时尤其需要核实 9 齿太阳轮的齿廓、变位和装配中心距。 [改型设计 §II 和图 2](https://t2r2.star.titech.ac.jp/rrws/file/CTT100885960/ATD100000413/SII2023.pdf#page=3) · [OpenTorque 原版](https://github.com/G-Levine/OpenTorque-Actuator)

**耐久与失效。** 论文的额定 37.6 N·m 和最大 80 N·m 均为理论规格。实物在 ±90°、0.1 Hz、最大负载 19.6 N·m 并对电机强制风冷的条件下往复。全 POTICON 齿轮组约 2 h 后太阳轮失效，换用 POM 太阳轮的齿轮组约 46 h 后打印内齿圈失效。这组试验给出了材料、填充结构和往复工况的记录范例，时长对应所试样件及工艺。 [规格表](https://t2r2.star.titech.ac.jp/rrws/file/CTT100885960/ATD100000413/SII2023.pdf#page=2) · [耐久试验 §IV-E](https://t2r2.star.titech.ac.jp/rrws/file/CTT100885960/ATD100000413/SII2023.pdf#page=6)

**Modified layout.** Yoshida and colleagues built an OpenTorque derivative. A 48 V X8318S brushless motor drives the sun through a flange. The ring is fixed and the carrier is the output. The spur stage uses 9/27/63 teeth, three planets, a 1.5 mm module, and a 20° pressure angle. Two deep-groove ball bearings support the output, and a pair of ball bearings supports each planet. The assembly envelope is Ø114 × 116.5 mm and its mass is 1.381 kg. The paper shows the modified assembly. The upstream repository provides the original STEP files and bill of materials. Reconstructing the derivative calls for checking the 9-tooth sun profile, any profile shift, and the assembled center distance. [Derivative design §II and Fig. 2](https://t2r2.star.titech.ac.jp/rrws/file/CTT100885960/ATD100000413/SII2023.pdf#page=3) · [Original OpenTorque design](https://github.com/G-Levine/OpenTorque-Actuator)

**Endurance and failure.** The paper gives theoretical torque ratings of 37.6 N·m rated and 80 N·m maximum. With forced-air motor cooling, the bench oscillated ±90° at 0.1 Hz and reached 19.6 N·m peak load. The POTICON gearset's sun failed after about 2 h. With a POM sun, the printed ring failed after about 46 h. The test shows how to document material, infill, and oscillating duty. The times apply to the tested builds and processes. [Specification table](https://t2r2.star.titech.ac.jp/rrws/file/CTT100885960/ATD100000413/SII2023.pdf#page=2) · [Endurance test §IV-E](https://t2r2.star.titech.ac.jp/rrws/file/CTT100885960/ATD100000413/SII2023.pdf#page=6)

### ODRI Solo8

**结构与装配。** T-Motor 4004（300 KV）经两级 AT3 同步带驱动输出，两级均由 10 齿主动轮带动 30 齿从动轮，中间轴联接两级。Core v1.1 的前后级带宽分别为 4 和 6 mm，节线长分别为 150 和 201 mm。作者硬件库按版本提供加工图、打印件、物料表、张紧件和装配顺序。 [论文 §II-A](https://arxiv.org/pdf/1910.00093v2#page=2) · [Core v1 硬件文件](https://github.com/open-dynamic-robot-initiative/open_robot_actuator_hardware/blob/master/mechanics/actuator_module_v1/README.md) · [Core v1.1 物料规格](https://github.com/open-dynamic-robot-initiative/open_robot_actuator_hardware/blob/master/mechanics/actuator_module_v1/actuator_module_v1.1.md)

**规格与试验。** Core v1.1 文档列出 12 A 时的最大输出规格 2.5 N·m。原始论文报告了电流换算扭矩，并以外部力传感器检验足端力。零主动阻尼试验中，足端竖向指令刚度为 360 N/m，实测约 266 N/m，属于整腿闭环指标。若要复算关节自身的回差和刚度，需要两级带的预张紧、载荷–位移曲线及单轴扭矩–转角试验。 [Core v1.1 规格](https://github.com/open-dynamic-robot-initiative/open_robot_actuator_hardware/blob/master/mechanics/actuator_module_v1/actuator_module_v1.1.md) · [整腿力试验](https://arxiv.org/pdf/1910.00093v2#page=4)

**Layout and assembly.** A 300 KV T-Motor 4004 drives two AT3 timing belt stages through an intermediate shaft. Each stage has a 10-tooth driver and a 30-tooth driven pulley. Core v1.1 uses 4 mm and 6 mm belt widths and pitch lengths of 150 mm and 201 mm for the first and second stages. The hardware repository provides revision-specific machining drawings, printed parts, bills of materials, tensioner parts, and assembly instructions. [Paper §II-A](https://arxiv.org/pdf/1910.00093v2#page=2) · [Core v1 hardware files](https://github.com/open-dynamic-robot-initiative/open_robot_actuator_hardware/blob/master/mechanics/actuator_module_v1/README.md) · [Core v1.1 parts list](https://github.com/open-dynamic-robot-initiative/open_robot_actuator_hardware/blob/master/mechanics/actuator_module_v1/actuator_module_v1.1.md)

**Specifications and tests.** The Core v1.1 documentation specifies a maximum output of 2.5 N·m at 12 A. The paper reports torque estimated from current and measures foot force with an external sensor. With active damping set to zero and vertical foot stiffness commanded at 360 N/m, the measured closed-loop leg stiffness is approximately 266 N/m. Joint backlash and torsional stiffness need belt pretension, load–deflection curves, and a single-axis torque–angle test. [Core v1.1 specification](https://github.com/open-dynamic-robot-initiative/open_robot_actuator_hardware/blob/master/mechanics/actuator_module_v1/actuator_module_v1.1.md) · [Leg force tests](https://arxiv.org/pdf/1910.00093v2#page=4)

### Twente Cycloidal

**结构对照。** Roozing 等制作两款 11∶1 实物。电机驱动偏心轴，摆线盘通过 6 枚输出销驱动输出端。两款偏心距均为 2.025 mm，外周轮廓均以 12 个节距位置为基础，针轮式采用独立滚轮，无针轮式由固定外周轮廓提供约束。作者公开了两型 CAD、生成参数与台架脚本。 [论文 §III](https://ris.utwente.nl/ws/portalfiles/portal/459833656/Experimental_comparison_of_pinwheel_and_non-pinwheel_designs_of_3D-printed_cycloidal_gearing_for_robotics.pdf#page=3) · [机械设计与台架代码](https://github.com/geez0x1/2023-cycloidal-drive-nonpinwheel)

**同台架测试。** 按针轮式／无针轮式顺序，2 rad/s 时 RMS 传动误差为 0.38°／0.56°，最大游隙为 0.35°／0.30°。锁止输出并由电流估算扭矩，得到等效刚度 1271／1468 N·m/rad。10 h 往复试验后，两型的游隙约增至初值的两倍。可复用的是同角度、同工况比较传动误差与磨损的试验方法。复算齿面需单独建立摆线轮廓和多接触点模型。 [论文 §IV 和表 IV](https://doi.org/10.1109/ICRA57147.2024.10610250) · [公开全文](https://ris.utwente.nl/ws/portalfiles/portal/459833656/Experimental_comparison_of_pinwheel_and_non-pinwheel_designs_of_3D-printed_cycloidal_gearing_for_robotics.pdf)

**Design comparison.** Roozing and Roozing built two 11:1 prototypes. The motor drives an eccentric shaft and the cycloidal discs drive the output through six pins. Both use a 2.025 mm eccentricity and an outer profile based on 12 pitch positions. One design uses separate rollers and the other uses a fixed outer profile. The authors publish CAD, generation parameters, and bench scripts. [Paper §III](https://ris.utwente.nl/ws/portalfiles/portal/459833656/Experimental_comparison_of_pinwheel_and_non-pinwheel_designs_of_3D-printed_cycloidal_gearing_for_robotics.pdf#page=3) · [Mechanical design and bench code](https://github.com/geez0x1/2023-cycloidal-drive-nonpinwheel)

**Common-rig tests.** For the pinwheel and non-pinwheel prototypes respectively, RMS transmission errors at 2 rad/s were 0.38° and 0.56°, with maximum play of 0.35° and 0.30°. A locked-output test with torque estimated from current gave equivalent stiffnesses of 1271 and 1468 N·m/rad. After a 10 h oscillating test, play had roughly doubled in each prototype. The test method can be reused to compare transmission error and wear at matched angles and duty points. Replaying tooth contact requires a cycloidal profile and a separate multi-contact model. [Paper §IV and Table IV](https://doi.org/10.1109/ICRA57147.2024.10610250) · [Full text](https://ris.utwente.nl/ws/portalfiles/portal/459833656/Experimental_comparison_of_pinwheel_and_non-pinwheel_designs_of_3D-printed_cycloidal_gearing_for_robotics.pdf)

### ETH ANYdrive V1

**结构与测量。** 早期 ANYdrive 将无刷电机、应变波减速器（常称谐波减速器）和旋转弹簧串联。绝对编码器测关节位置和弹簧挠转，后者按弹簧刚度折算输出扭矩。论文与专利剖面公开了中空输出、轴承支承和弹簧布置，制造复现仍需弹簧曲线、装配尺寸与公差。48 V 样机的速度上限约 12 rad/s，最大扭矩约 40 N·m，两值分别给出。 [ETH 实验室页面](https://rsl.ethz.ch/robots-media/actuators/anydrive.html) · [作者论文](https://dbellicoso.github.io/publications/files/hutter2017anymaltoward.pdf#page=7) · [公开专利图 1–3](https://patents.google.com/patent/EP3275602A1/en)

**控制台架。** 单轴闭环扭矩带宽在小幅激励下约 70 Hz，在 10 N·m 幅值下约 24 Hz。该对照可用于规划多幅值扭矩扫频与阶跃试验。记录带宽时应同时记录激励幅值、输出端约束和弹簧标定。 [作者台架试验](https://dbellicoso.github.io/publications/files/hutter2017anymaltoward.pdf#page=8)

**Layout and sensing.** Early ANYdrive hardware puts a brushless motor, a strain-wave reducer, and a rotary spring in series. Absolute encoders measure joint position and spring deflection. The spring rate converts deflection to output torque. The paper and patent illustrate the hollow output, bearing arrangement, and spring layout. A manufacturing replay needs the spring curve, assembly dimensions, and tolerances. The 48 V actuator has separate specified maxima of roughly 12 rad/s and 40 N·m. [ETH lab overview](https://rsl.ethz.ch/robots-media/actuators/anydrive.html) · [Authors' paper](https://dbellicoso.github.io/publications/files/hutter2017anymaltoward.pdf#page=7) · [Patent Figs. 1–3](https://patents.google.com/patent/EP3275602A1/en)

**Control bench.** The single-axis closed-loop torque bandwidth was about 70 Hz under small-amplitude excitation and about 24 Hz at 10 N·m amplitude. This provides a reference for planning frequency sweeps and steps at several torque amplitudes. Record the excitation amplitude, output constraint, and spring calibration alongside bandwidth. [Authors' bench test](https://dbellicoso.github.io/publications/files/hutter2017anymaltoward.pdf#page=8)

## 用于本项目 · Using the cases in this project

固定内齿圈、太阳轮输入、行星架输出时，可先按 `i = 1 + z_r/z_s` 核对前三例的名义速比。COMPAct 已有本项目的公开记录复算。Mini Cheetah 可补充第二套齿数、模数及支承配置。OpenTorque 改型可用于检查小齿数齿廓、打印材料和温升敏感性所需的新增输入。录入前应核对名义齿宽与实装有效齿宽、支承柔度和材料数据。同步带、摆线及串联弹性案例提供装配和试验对照，接触与分载需采用各自的模型。 [项目工程输入指南](../../docs/practical_workflow.md) · [复算接口与单位](../../docs/api.md)

For fixed-ring, sun-input, carrier-output stages, use `i = 1 + z_r/z_s` to check the first three nominal ratios. COMPAct has a project replay of its public records. Mini Cheetah provides a second set of tooth counts, module, and supports. Modified OpenTorque highlights the inputs needed for low tooth counts, printed materials, and thermal sensitivity. Check nominal and effective assembled face width, support compliance, and material data before running a case. The belt, cycloidal, and series-elastic cases provide assembly and test references. Their contact and load distribution require architecture-specific models. [Engineering input guide](../../docs/practical_workflow.en.md) · [Calculation API and units](../../docs/api.en.md)
