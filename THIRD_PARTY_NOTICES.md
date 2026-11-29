# 许可证与依赖

本项目以AGPL-3.0-only发布，完整许可证见[LICENSE](LICENSE)。源码包含机器人关节系统、齿轮几何与接触、支承、机电、热及工程输出模块；所有模块在本仓库中维护，使用时保留适用的版权和许可证声明。

运行依赖NumPy和SciPy，绘图可选依赖Matplotlib。依赖由环境安装，各自适用其开源许可证；依赖清单见`pyproject.toml`。

公开案例的硬件需求和尺寸资料在案例文档中注明。7.2∶1 样机对标固定引用 Singh 等人的设计和台架数据，上游按 MIT 许可发布。我们从源文件复算并保存独立脚本、对照图和派生表。空载回差在扭转对照中是来源已注明的实测输入，同试次等效柔度在结果中明确标为拟合。[来源清单](benchmarks/reference/compact_sspg/source.json) · [上游许可](benchmarks/reference/compact_sspg/LICENSE.upstream)
