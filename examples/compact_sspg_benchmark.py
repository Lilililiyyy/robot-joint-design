"""复算公开实测的7.2∶1单级行星关节，分开记录台架复算与模型误差。"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import csv
import hashlib
import json
import math
from pathlib import Path
import tempfile
from urllib.request import urlopen

import numpy as np

from gear_contact.io import write_json
from robot_joint import PlanetaryStage, coupled_planet_contacts, gear_pairs, stage_geometry


REFERENCE = next(parent for parent in Path(__file__).resolve().parents
                 if (parent/'pyproject.toml').is_file())/'benchmarks/reference/compact_sspg'
HARDWARE = Path('plots/hardware_results')
STIFFNESS = HARDWARE/'transmission_stiffness/transmission_stiffness_sspg.csv'
BACKLASH = HARDWARE/'no_load_backlash/sspg_backlash_sine_vel_2.500tps_2.00s.csv'
EFFICIENCY = HARDWARE/'power_efficiency/SSPG_MN8014_7_2_power_eff_data'
CAD = Path('CADs/SSPG/Equation_Files/MN8014/sspg_equations_7.2_7.3.txt')
PLANET = Path('CADs/Actuator_STL_files/sspg_7.2/sspg_planet.STL')


def source_files(directory, manifest, *, fetch=False):
    """下载显式固定版本或读取本地副本，按原始字节核对SHA-256。"""
    def load(item):
        relative = item['path']
        target = directory/relative
        if target.is_file():
            content = target.read_bytes()
        elif fetch:
            url = 'https://raw.githubusercontent.com/singhaman1750/COMPAct/'+manifest['revision']+'/'+relative
            with urlopen(url, timeout=40) as response:
                content = response.read()
        else:
            raise FileNotFoundError(f'缺少{relative}，可用--fetch下载固定版本')
        if len(content) != item['bytes'] or hashlib.sha256(content).hexdigest() != item['sha256']:
            raise ValueError(f'源文件校验失败：{relative}')
        if not target.is_file():
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_bytes(content)

    with ThreadPoolExecutor(max_workers=8 if fetch else 1) as pool:
        list(pool.map(load, manifest['files']))


def read_columns(path, names):
    """仅加载所需CSV字段，拒绝缺失、空数据和非有限值。"""
    with path.open(encoding='utf-8', newline='') as stream:
        columns = next(csv.reader(stream))
        if any(name not in columns for name in names):
            raise ValueError(f'缺少必需CSV列：{path.name}')
        result = np.loadtxt(stream, delimiter=',', usecols=[columns.index(name) for name in names], ndmin=2)
    if not result.size or not np.all(np.isfinite(result)):
        raise ValueError(f'CSV中没有有效数组：{path.name}')
    return result.T


def fit_branch(torque, angle):
    """拟合输出端角度θ=a+cT，刚度为柔度斜率的倒数。"""
    c, a = np.polyfit(torque, angle, 1)
    if c <= 0:
        raise ValueError('分支拟合柔度非正')
    return {'stiffness_n_m_per_rad': float(1/c), 'zero_intercept_rad': float(a),
            'sample_count': len(torque), 'rmse_rad': rmse(angle-(a+c*torque))}


def rmse(residual):
    return float(np.sqrt(np.mean(np.asarray(residual)**2)))


def nominal_geometry(root, stage):
    """将CAD参数和行星STL轴向长度与当前模型输入交叉核对。"""
    declarations = dict(line.split('=', 1) for line in (root/CAD).read_text(encoding='utf-8').splitlines() if '=' in line)
    params = {name.strip().strip('"'): value.strip() for name, value in declarations.items()}
    geometry = stage_geometry(stage)
    entries = {'Ns': stage.sun_teeth, 'Np': stage.planet_teeth, 'Nr': stage.ring_teeth,
               'module': 1e3*stage.module_m, 'num_planet': stage.planet_count,
               'fw_p': 1e3*stage.face_width_m, 'carrier_PCD': 2e3*geometry['carrier_radius_m']}
    for name, value in entries.items():
        if not math.isclose(float(params[name]), value, abs_tol=1e-10):
            raise ValueError(f'输入与固定版本CAD参数不符：{name}')
    if not math.isclose(float(params['pressure_angle'].removesuffix('deg')), math.degrees(stage.pressure_angle_rad)):
        raise ValueError('压力角与CAD参数不符')
    # 二进制STL每个三角形为50字节，顶点坐标以mm表示。
    stl = (root/PLANET).read_bytes()
    count = int.from_bytes(stl[80:84], 'little')
    if len(stl) != 84+50*count:
        raise ValueError('行星STL长度与三角形计数不符')
    triangle = np.dtype([('normal', '<f4', (3,)), ('vertices', '<f4', (3, 3)), ('attribute', '<u2')])
    z = np.frombuffer(stl, dtype=triangle, offset=84)['vertices'][..., 2]
    width_mm = float(np.ptp(z.astype(float)))
    if not math.isclose(width_mm, entries['fw_p'], abs_tol=1e-4):
        raise ValueError('行星STL轴向长度与齿宽不符')
    return {'ratio': geometry['ratio'], 'carrier_pcd_mm': entries['carrier_PCD'],
            'adjacent_tip_clearance_mm': geometry['adjacent_tip_clearance_m']*1e3,
            'planet_face_width_mm': entries['fw_p'], 'planet_stl_axial_width_mm': width_mm,
            'cad_matches_input': True, 'mesh_contact_ratio': {
                name: pair.transverse_contact_ratio for name, pair in gear_pairs(stage).items()}}


def replay_backlash(root, ratio):
    time, motor, output, published = read_columns(root/BACKLASH,
        ('time_s', 'odrive_pos_rad', 'output_pos_rad', 'backlash_rad'))
    # 原输出编码器极性与电机反向，统一方向后求相对输出角。
    difference = (motor-motor[0])/ratio+(output-output[0])
    span = float(np.ptp(difference))
    return {'sample_count': len(time), 'peak_to_peak_rad': span, 'peak_to_peak_deg': math.degrees(span),
            'max_difference_from_published_column_rad': float(np.max(np.abs(difference-published)))}, (time, difference)


def replay_efficiency(root):
    """复现10≤t<20 s的稳态口径，并按整工况留出奇数扭矩工况。"""
    rows = []
    conditions = [(torque, rpm) for rpm in (10, 20, 30, 40, 50) for torque in range(1, 19)]
    for torque, rpm in conditions:
        path = root/EFFICIENCY/f'{torque:.2f}_{rpm}.csv'
        time, actual_torque, actual_rpm, voltage, current = read_columns(path,
            ('time_s', 'loadcell_torque_nm', 'test_velocity', 'test_voltage', 'test_current'))
        mask = (time >= 10) & (time < 20)
        if not mask.any() or time[mask][0] > 10.05 or time[mask][-1] < 19.95:
            raise ValueError(f'稳态窗口不完整：{path.name}')
        mean_torque = abs(float(actual_torque[mask].mean()))
        mean_rpm = abs(float(actual_rpm[mask].mean()))
        output_power = mean_torque*mean_rpm*math.tau/60
        command_power = torque*rpm*math.tau/60
        electrical_power = float(voltage[mask].mean()*current[mask].mean())
        if command_power <= 0 or electrical_power <= 0:
            raise ValueError(f'效率分母非正：{path.name}')
        rows.append({'command_torque_n_m': torque, 'command_rpm': rpm, 'sample_count': int(mask.sum()),
                     'loadcell_torque_n_m': mean_torque, 'output_rpm': mean_rpm, 'output_power_w': output_power,
                     'command_power_w': command_power, 'electrical_power_w': electrical_power,
                     'command_referenced_ratio': output_power/command_power,
                     'overall_ratio': output_power/electrical_power,
                     'split': 'fit' if torque%2 == 0 else 'verification' if torque > 1 else 'outside_fit_range'})
    fitted = {(row['command_torque_n_m'], row['command_rpm']): row['command_referenced_ratio']
              for row in rows if row['split']=='fit'}
    constant = float(np.mean(list(fitted.values())))
    errors, table_errors = [], []
    for row in rows:
        row['constant_fit_ratio'] = constant
        row['adjacent_torque_fit_ratio'] = None
        if row['split']=='verification':
            t, rpm = row['command_torque_n_m'], row['command_rpm']
            interpolated = (fitted[t-1, rpm]+fitted[t+1, rpm])/2
            row['adjacent_torque_fit_ratio'] = interpolated
            errors.append(constant-row['command_referenced_ratio'])
            table_errors.append(interpolated-row['command_referenced_ratio'])
    report = {'condition_count': len(rows), 'fit_count': len(fitted), 'verification_count': len(errors),
              'outside_fit_range_count': sum(row['split']=='outside_fit_range' for row in rows),
              'command_referenced_range': [fn(row['command_referenced_ratio'] for row in rows) for fn in (min, max)],
              'overall_range': [fn(row['overall_ratio'] for row in rows) for fn in (min, max)],
              'constant_fit_ratio': constant, 'constant_verification_rmse': rmse(errors),
              'adjacent_torque_verification_rmse': rmse(table_errors)}
    return report, rows


def replay_torsion(root, stage, config, backlash):
    time, input_angle, torque = read_columns(root/STIFFNESS, ('time_s', 'encoder_pos_rad', 'output_torque_Nm'))
    angle = input_angle/stage_geometry(stage)['ratio']
    fits = {name: fit_branch(torque[mask], angle[mask]) for name, mask in
            (('positive', torque > 0), ('negative', torque < 0))}
    # 只调共同测量角零点，保留原试次的同一指令下的加载与卸载散布。
    rows = []
    for sign in (1, -1):
        for magnitude in config['output_torque_magnitudes_n_m']:
            value = sign*magnitude
            measured = angle[np.isclose(torque, value, rtol=0, atol=1e-9)]
            if not measured.size:
                raise ValueError(f'公开试次没有指定的指令扭矩：{value:g} N·m')
            sharing, contacts = coupled_planet_contacts(stage, value, config['load_sharing'], config['mesh'])
            twist = sharing['output_elastic_twist_rad']
            rows.append({'command_torque_n_m': value, 'measured_angle_rad': float(measured.mean()),
                'sample_count_at_torque': len(measured), 'measured_angle_spread_rad': float(np.ptp(measured)),
                'calculated_mesh_and_path_twist_rad': twist, 'calculated_angle_rad': twist+sign*backlash/2,
                'calculated_tangent_stiffness_n_m_per_rad': sharing['output_torsional_stiffness_n_m_per_rad'],
                'calculated_peak_pressure_pa': max(contact.summary['max_pressure_pa']
                    for mesh in contacts.values() for contact in mesh),
                'load_share_factor': sharing['load_share_factor'],
                'torque_residual_n_m': sharing['diagnostics']['output_torque_balance_n_m'],
                'path_residual_m': sharing['coupling']['path_residual_m']})
    t = np.array([row['command_torque_n_m'] for row in rows])
    baseline = np.array([row['calculated_angle_rad'] for row in rows])
    difference = np.array([row['measured_angle_rad'] for row in rows])-baseline
    offset = float(difference.mean())
    compliance, fitted_zero = np.polyfit(t, difference, 1)
    window_fits = {}
    for name, mask in (('positive', t > 0), ('negative', t < 0)):
        window_fits[name] = {'bench_stiffness_n_m_per_rad': fit_branch(t[mask], (baseline+difference)[mask])[
            'stiffness_n_m_per_rad'], 'model_stiffness_n_m_per_rad': fit_branch(t[mask], baseline[mask])[
            'stiffness_n_m_per_rad']}
    for row, tau, model, delta in zip(rows, t, baseline, difference):
        row['zero_aligned_angle_rad'] = float(model+offset)
        row['zero_aligned_residual_rad'] = float(delta-offset)
        row['series_fitted_angle_rad'] = float(model+compliance*tau+fitted_zero)
    return {'sample_count': len(time), 'source_trace_count': 1, 'full_trace_branch_fits': fits,
            'paper_stiffness_n_m_per_rad': {'positive': 238.4, 'negative': 247.0},
            'matched_torque_point_fits': window_fits,
            'model_point_count': len(rows), 'zero_aligned_rmse_rad': rmse(difference-offset),
            'fitted_series_compliance_rad_per_n_m': float(compliance),
            'same_trace_series_fit_rmse_rad': rmse(difference-compliance*t-fitted_zero),
            'independent_torsion_verification': False,
            'maximum_absolute_torque_residual_n_m': max(abs(row['torque_residual_n_m']) for row in rows),
            'maximum_path_residual_m': max(row['path_residual_m'] for row in rows)}, rows, (torque, angle)


def write_table(path, rows):
    with path.open('w', encoding='utf-8', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)


def run(source_dir, output, *, fetch=False, plots=False):
    manifest = json.loads((REFERENCE/'source.json').read_text(encoding='utf-8'))
    config = json.loads((REFERENCE/'model_input.json').read_text(encoding='utf-8'))
    root, folder = Path(source_dir), Path(output)
    if folder.resolve() == root.resolve() or root.resolve().is_relative_to(folder.resolve()):
        raise ValueError('输出目录应与原始数据目录分开')
    source_files(root, manifest, fetch=fetch)
    stage = PlanetaryStage(**config['stage'])
    geometry = nominal_geometry(root, stage)
    backlash, backlash_trace = replay_backlash(root, geometry['ratio'])
    efficiency, efficiency_rows = replay_efficiency(root)
    torsion, torsion_rows, torsion_trace = replay_torsion(root, stage, config, backlash['peak_to_peak_rad'])
    summary = {'upstream_revision': manifest['revision'], 'geometry': geometry, 'backlash': backlash,
               'torsion': torsion, 'efficiency': efficiency,
               'mechanical_scope': '同拓扑名义CAD和假设等效各向同性PLA的齿面及路径柔度计算。使用独立空载试验回差作为输入。'
               '销、太阳支承及材料输入未作实测标定，串联柔度仅为同试次等效拟合。',
               'physical_validation': {'public_data_replay': True, 'independent_torsion_run': False,
                   'planet_load_or_contact_pressure': False, 'thermal_or_durability': False}}
    folder.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='.compact_sspg_', dir=folder.parent) as temporary:
        draft = Path(temporary)
        write_json(draft/'summary.json', summary)
        write_table(draft/'torsion_points.csv', torsion_rows)
        write_table(draft/'efficiency_conditions.csv', efficiency_rows)
        if plots:
            from examples.compact_sspg_figures import plot
            plot(draft, torsion_trace, backlash_trace, torsion_rows, efficiency_rows, efficiency['constant_fit_ratio'])
        paths = sorted(draft.iterdir())
        write_json(draft/'manifest.json', {'upstream_revision': manifest['revision'],
            'input_sha256': {name: hashlib.sha256((REFERENCE/name).read_bytes()).hexdigest()
                             for name in ('source.json', 'model_input.json')},
            'files': {path.name: hashlib.sha256(path.read_bytes()).hexdigest() for path in paths}})
        folder.mkdir(parents=True, exist_ok=True)
        for path in paths+[draft/'manifest.json']:
            path.replace(folder/path.name)
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source-dir', type=Path, required=True, help='固定版本源文件缓存根目录')
    parser.add_argument('--output', type=Path, required=True, help='对标结果目录')
    parser.add_argument('--fetch', action='store_true', help='从固定版本下载缺少的源文件')
    parser.add_argument('--plots', action='store_true', help='绘制中英蓝红对比图')
    args = parser.parse_args()
    result = run(args.source_dir, args.output, fetch=args.fetch, plots=args.plots)
    print(json.dumps({'公开版本': result['upstream_revision'], '效率工况数': result['efficiency']['condition_count'],
                      '模型扭矩点数': result['torsion']['model_point_count']}, ensure_ascii=False))


if __name__ == '__main__':
    main()
