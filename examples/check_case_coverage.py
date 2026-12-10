"""用已有案例输入复核支承参考点、电机回馈需求及等效扭转柔度。"""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from examples.compact_sspg_benchmark import read_columns, rmse
from gear_contact.io import write_json
from robot_joint.electromechanical import motor_duty
from robot_joint.precision import reversal_curve
from robot_joint.support import support_response


ROOT = next(parent for parent in Path(__file__).resolve().parents
            if (parent / 'pyproject.toml').is_file())
DFKI = ROOT / 'examples/dfki_pendulum_case.json'
MN8014 = ROOT / 'examples/results/mn8014_assembly/nominal_flexible.json'
COMPACT = ROOT / 'benchmarks/results/compact_sspg/torsion_points.csv'


def check_dfki_support(config):
    """把同一凝聚刚度改写到轴承中点，比较载荷端口响应。"""
    support = config['support']
    original_offset = support['reference_offset_m']
    shifted_offset = config['bearings']['load_offset_m']
    distance = shifted_offset - original_offset
    transform = np.eye(6)
    transform[0, 4], transform[1, 3] = distance, -distance
    original_stiffness = np.asarray(support['stiffness_matrix'])
    shifted_stiffness = transform.T @ original_stiffness @ transform
    rows = []
    for duty in config['duty_segments']:
        wrench = duty['output_wrench']
        original = support_response(wrench, original_stiffness, reference_offset_m=original_offset)
        shifted = support_response(wrench, shifted_stiffness, reference_offset_m=shifted_offset)
        displacement_difference = np.subtract(original['displacement_m'], shifted['displacement_m'])
        rotation_difference = np.subtract(original['rotation_rad'], shifted['rotation_rad'])
        rows.append({
            'label': duty['label'],
            'displacement_difference_m': float(np.max(np.abs(displacement_difference))),
            'rotation_difference_rad': float(np.max(np.abs(rotation_difference))),
            'strain_energy_difference_j': abs(original['strain_energy_j'] - shifted['strain_energy_j']),
        })
    return {
        'scope': '同一凝聚刚度在不同参考点的数值一致性。',
        'original_reference_offset_m': original_offset,
        'shifted_reference_offset_m': shifted_offset,
        'condition_count': len(rows),
        'maximum_displacement_difference_m': max(row['displacement_difference_m'] for row in rows),
        'maximum_rotation_difference_rad': max(row['rotation_difference_rad'] for row in rows),
        'maximum_strain_energy_difference_j': max(row['strain_energy_difference_j'] for row in rows),
        'conditions': rows,
    }


def check_mn8014_regeneration(config):
    fields = {'duration_s', 'output_torque_n_m', 'output_speed_rad_s', 'output_acceleration_rad_s2'}
    duties = config['duty_segments']
    inputs = [{key: value for key, value in duty.items() if key in fields} for duty in duties]
    stage = config['stage']
    ratio = 1 + stage['ring_teeth'] / stage['sun_teeth']
    motor = motor_duty(inputs, ratio, motor=config['motor'], **config['drive'])
    rows = []
    for duty, segment in zip(duties, motor['segments']):
        power = max(0.0, -segment['electrical_power_w'])
        rows.append({'label': duty['label'], 'duration_s': segment['duration_s'],
                     'regenerated_electrical_power_w': power,
                     'regenerated_electrical_energy_j': power * segment['duration_s']})
    return {
        'scope': '沿用名义柔性座四段工况和驱动输入，复算电机端回馈功率及能量。',
        'maximum_regenerated_electrical_power_w': max(row['regenerated_electrical_power_w'] for row in rows),
        'total_regenerated_electrical_energy_j': sum(row['regenerated_electrical_energy_j'] for row in rows),
        'maximum_electromechanical_balance_residual_w': motor['maximum_power_residual_w'],
        'missing_for_bus_voltage_check': ['直流供电与电压限值', '有效母线电容', '逆变效率和回馈吸收能力'],
        'conditions': rows,
    }


def check_compact_compliance(path):
    """用同一次扫描的不同扭矩点拟合和留出核对等效柔度。"""
    torque, measured, nominal = read_columns(path, (
        'command_torque_n_m', 'measured_angle_rad', 'calculated_angle_rad',
    ))
    fit_torques = [-20, -10, -2, 2, 10, 20]
    held_out_torques = [-15, -5, 5, 15]
    fit = np.isin(torque, fit_torques)
    if not (np.array_equal(np.sort(torque[fit]), fit_torques)
            and np.array_equal(np.sort(torque[~fit]), held_out_torques)):
        raise ValueError('扭转对照点与约定的拟合、留出划分不符')
    discrepancy = measured - nominal
    nominal_offset = float(discrepancy[fit].mean())
    compliance, offset = np.polyfit(torque[fit], discrepancy[fit], 1)
    if compliance <= 0:
        raise ValueError('拟合得到的附加等效柔度必须为正')
    correction = reversal_curve(torque, output_backlash_rad=0.0,
                               torsional_stiffness_n_m_per_rad=1 / compliance)
    baseline = nominal + nominal_offset
    fitted = nominal + offset + np.asarray(correction['positive_envelope_rad'])
    return {
        'scope': '同一公开扭转扫描的载荷点留出。附加等效柔度涵盖尚未分离的总成和装夹响应。',
        'fit_torques_n_m': torque[fit].tolist(),
        'held_out_torques_n_m': torque[~fit].tolist(),
        'equivalent_compliance_rad_per_n_m': float(compliance),
        'equivalent_stiffness_n_m_per_rad': float(1 / compliance),
        'nominal_zero_offset_rad': nominal_offset,
        'calibrated_zero_offset_rad': float(offset),
        'nominal_held_out_rmse_rad': rmse(measured[~fit] - baseline[~fit]),
        'calibrated_held_out_rmse_rad': rmse(measured[~fit] - fitted[~fit]),
        'independent_trial_verification': False,
        'held_out_points': [
            {'torque_n_m': float(t), 'measured_angle_rad': float(m),
             'nominal_angle_rad': float(n), 'calibrated_angle_rad': float(f)}
            for t, m, n, f in zip(torque[~fit], measured[~fit], baseline[~fit], fitted[~fit])
        ],
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True, help='补充校核 JSON 输出路径')
    args = parser.parse_args()
    inputs = (DFKI, MN8014, COMPACT)
    if args.output.resolve() in {path.resolve() for path in inputs}:
        parser.error('输出路径不能覆盖案例输入')
    summary = {
        'inputs_sha256': {path.relative_to(ROOT).as_posix(): hashlib.sha256(path.read_bytes()).hexdigest()
                          for path in inputs},
        'C01_support_reference': check_dfki_support(json.loads(DFKI.read_bytes())),
        'C02_regeneration_demand': check_mn8014_regeneration(json.loads(MN8014.read_bytes())),
        'C04_equivalent_torsion_compliance': check_compact_compliance(COMPACT),
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    write_json(args.output, summary)


if __name__ == '__main__':
    main()
