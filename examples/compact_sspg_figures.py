"""台架对标双色图。曲线、残差和回差均追溯到固定版本的公开数据。"""
import numpy as np

from robot_joint.figure_style import BLUE, RED, publication_settings, save_publication_figure


def plot(folder, torsion_trace, backlash_trace, torsion_rows, efficiency_rows, constant):
    """展示扭转主对照、空载回差以及各转速的指令基准功率比。"""
    import matplotlib as mpl
    import matplotlib.pyplot as plt
    from matplotlib.ticker import PercentFormatter

    rows = sorted(torsion_rows, key=lambda row: row['command_torque_n_m'])
    torque, angle = torsion_trace
    time, backlash = backlash_trace
    for language in ('zh', 'en'):
        zh = language == 'zh'
        with mpl.rc_context(publication_settings(language)):
            figure = plt.figure(figsize=(10, 6.65), layout='constrained')
            grid = figure.add_gridspec(2, 2, width_ratios=(1.2, 1))
            torsion = figure.add_subplot(grid[:, 0])
            lash = figure.add_subplot(grid[0, 1])
            efficiency = figure.add_subplot(grid[1, 1])
            try:
                torsion.plot(torque, np.degrees(angle), color=BLUE,
                             label='台架完整扫描' if zh else 'Bench sweep')
                for index, sign in enumerate((-1, 1)):
                    branch = [row for row in rows if sign*row['command_torque_n_m'] > 0]
                    t = [row['command_torque_n_m'] for row in branch]
                    torsion.plot(t, np.degrees([row['zero_aligned_angle_rad'] for row in branch]),
                                 color=RED, marker='o',
                                 label=('名义齿面与路径模型' if zh else 'Nominal mesh and load paths') if not index else None)
                    torsion.plot(t, np.degrees([row['series_fitted_angle_rad'] for row in branch]),
                                 color=RED, linestyle='--',
                                 label=('同试次串联柔度拟合' if zh else 'Series fit on same run') if not index else None)
                torsion.set(xlabel='指令输出扭矩 (N·m)' if zh else 'Commanded output torque (N·m)',
                            ylabel='输出侧相对角度 (°)' if zh else 'Relative angle, output side (°)')
                torsion.legend(loc='upper left')

                lash.plot(time-time[0], np.degrees(backlash), color=BLUE)
                for value in (backlash.min(), backlash.max()):
                    lash.axhline(np.degrees(value), color=RED, linestyle='--')
                lash.set(xlabel='记录时间 (s)' if zh else 'Elapsed time (s)',
                         ylabel='编码器相对角 (°)' if zh else 'Relative encoder angle (°)')

                for index, rpm in enumerate((10, 20, 30, 40, 50)):
                    points = [row for row in efficiency_rows if row['command_rpm'] == rpm]
                    efficiency.plot([row['command_torque_n_m'] for row in points],
                                    [row['command_referenced_ratio'] for row in points], color=BLUE,
                                    alpha=.36+index*.15, linestyle=('-', '--', '-.', ':', '-')[index],
                                    marker=('o', 's', '^', 'v', 'D')[index], label=f'{rpm}')
                efficiency.axhline(constant, color=RED, linestyle='--',
                                   label='常数拟合' if zh else 'Constant fit')
                efficiency.set(xlabel='指令输出扭矩 (N·m)' if zh else 'Commanded output torque (N·m)',
                               ylabel='指令基准功率比' if zh else 'Command-referenced power ratio')
                efficiency.yaxis.set_major_formatter(PercentFormatter(xmax=1, decimals=0))
                efficiency.legend(ncol=3, title='指令转速 (r/min)' if zh else 'Command speed (rpm)',
                                  loc='lower center')
                efficiency.set_ylim(.43, .85)
                for axis in (torsion, lash, efficiency):
                    axis.grid(axis='y', alpha=.18)
                save_publication_figure(figure, folder/f'benchmark_{language}',
                    title='7.2∶1 单级行星关节公开实测对标' if zh else 'Public bench benchmark of the 7.2:1 planetary joint',
                    language=language)
            finally:
                plt.close(figure)
