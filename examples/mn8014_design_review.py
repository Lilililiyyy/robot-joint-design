"""对独立入选的MN8014方案加密复算、检查装配与结构假设并比较公开样机几何。"""
import argparse
from collections import Counter
from copy import deepcopy
import csv
import json
import math
from pathlib import Path

from robot_joint import analyze_joint, analyze_joint_envelope, constraint_margins
from robot_joint.io import _write


ROOT = Path(__file__).resolve().parents[1]
METRICS = ('contact_pressure_pa', 'maximum_load_share_factor',
           'minimum_output_torsional_stiffness_n_m_per_rad', 'angle_budget_rad',
           'planet_pin_static', 'minimum_planet_bearing_static_safety_factor',
           'minimum_bearing_static_safety_factor', 'motor_temperature_k', 'gear_temperature_k')


def _support_requirement(result):
    """独立对角扭转支承项不影响LTCA时，从角度和刚度限值分别反算其下限。"""
    if any(result.inputs['support']['stiffness_matrix'][5][:5]) or result.inputs['mesh'].get('alignment_maps'):
        raise ValueError('本案例反算要求独立扭转项及无结构位移传递矩阵')
    limits = result.inputs['design_limits']
    rows = []
    for segment, case in zip(result.inputs['duty_segments'], result.cases):
        path = case['sharing']
        precision = case['precision']
        torque = float(segment['output_torque_n_m'])
        path_twist = path['output_elastic_twist_rad']
        if torque*path_twist < 0:
            raise ValueError('扭矩与路径弹性角须同向，方可使用本例串联反算')
        nonelastic = precision['deterministic_worst_case_error_rad']-abs(precision['output_elastic_twist_rad'])
        angle_room = limits['angle_budget_rad']-nonelastic-abs(path_twist)
        compliance_room = (1/limits['minimum_output_torsional_stiffness_n_m_per_rad']
                           - 1/path['output_torsional_stiffness_n_m_per_rad'])
        if angle_room <= 0 or compliance_room <= 0:
            raise ValueError('现有齿轮路径无法仅通过提高串联结构刚度满足限值')
        rows.append({'label':case['label'], 'minimum_for_angle_n_m_per_rad':abs(torque)/angle_room,
                     'minimum_for_stiffness_n_m_per_rad':1/compliance_room})
    return rows


def review_design(design_dir):
    design_dir = Path(design_dir)
    selection = json.loads((design_dir/'selection.json').read_text(encoding='utf-8'))
    if selection['status'] != 'selected':
        raise ValueError('需要先运行需求选型并得到入选方案')
    requirements = json.loads((design_dir/'requirements.json').read_text(encoding='utf-8'))
    nominal = json.loads((design_dir/'selected_input.json').read_text(encoding='utf-8'))
    detailed = deepcopy(nominal)
    detailed['mesh'].update(phases=48, strips=17)
    count = detailed['stage']['planet_count']
    gaps = [1e-5]+[0.]*(count-1)
    softened = deepcopy(detailed['support']['stiffness_matrix'])
    softened[5][5] *= .8
    target_kz = 420.
    target = deepcopy(detailed['support']['stiffness_matrix'])
    target[5][5] = target_kz
    gaps_override = {'positive_path_gaps_m':gaps, 'negative_path_gaps_m':gaps}
    study = analyze_joint_envelope(detailed, [
        {'id':'first_planet_gap', 'description':'在两扭矩方向分别给第1条路径加10 μm间隙',
         'overrides':{'load_sharing':gaps_override}},
        {'id':'lower_output_support', 'description':'仅输出端口的独立扭转刚度项降低20%',
         'overrides':{'support':{'stiffness_matrix':softened}}},
        {'id':'support_target_with_gap', 'description':'用420 N·m/rad结构目标并保留10 μm单路径间隙回代',
         'overrides':{'support':{'stiffness_matrix':target}, 'load_sharing':gaps_override}},
    ], required_checks=requirements['required_checks'])
    with (design_dir/'candidates.csv').open(encoding='utf-8-sig', newline='') as stream:
        candidate_rows = list(csv.DictReader(stream))
    screening = dict(Counter(row['status'] for row in candidate_rows))
    # 只有完成方案选择和复算后才读取样机齿轮数据；该数据不进入任何候选评分。
    reference = ROOT/'benchmarks/reference/compact_sspg/model_input.json'
    reference_stage = json.loads(reference.read_text(encoding='utf-8'))['stage']
    rows = []
    for record, result in zip(study['scenarios'], study['results']):
        rows.append({'id':record['id'], 'accepted':record['accepted'],
            'failed_checks':record['failed_checks'], 'required_checks_missing':record['required_checks_missing'],
            'checks':{name:record['checks'][name] for name in METRICS},
            'maximum_output_torque_residual_n_m':max(
                abs(case['sharing']['diagnostics']['output_torque_balance_n_m']) for case in result.cases)})
    floors = _support_requirement(study['results'][1])
    governing = max(floors, key=lambda row: max(row['minimum_for_angle_n_m_per_rad'],
                                                row['minimum_for_stiffness_n_m_per_rad']))
    # 齿面压力裕量较小，用更密的相位和条带复核组合情景。
    mesh_confirmation = deepcopy(study['results'][-1].inputs)
    mesh_confirmation['mesh'].update(phases=80, strips=25)
    confirmation = analyze_joint(mesh_confirmation)
    margins = constraint_margins(confirmation)
    unresolved = [name for name in requirements['required_checks']
                  if margins[name]['status'] not in ('passed', 'failed')]
    failed = [name for name, item in margins.items() if item['status'] == 'failed']
    # 从同齿数和模数组合中取下一档可装入的齿宽，复算压力裕量的代价。
    stage = nominal['stage']
    matching = [row for row in candidate_rows if row['evaluation_rank']
                and all(int(row[key]) == stage[key] for key in
                        ('sun_teeth','planet_teeth','ring_teeth','planet_count'))
                and float(row['module_m']) == stage['module_m']
                and float(row['face_width_m']) > stage['face_width_m']]
    wider_tradeoff = None
    if matching:
        wider = min(matching, key=lambda row: float(row['face_width_m']))
        alternative = deepcopy(mesh_confirmation)
        width = float(wider['face_width_m'])
        alternative['case_id'] = requirements['design_id']+'_'+wider['candidate_id']+'__support_target_with_gap'
        alternative['stage']['face_width_m'] = width
        alternative['planet_support']['pins']['support_span_m'] = float(wider['pin_support_span_m'])
        analysis = analyze_joint(alternative)
        tradeoff_checks = constraint_margins(analysis)
        wider_tradeoff = {'candidate_id':wider['candidate_id'], 'input':alternative,
            'face_width_m':width, 'pin_support_span_m':float(wider['pin_support_span_m']),
            'axial_stack_m':float(wider['axial_stack_m']), 'gear_blank_mass_kg':float(wider['gear_blank_mass_kg']),
            'failed_checks':[name for name, check in tradeoff_checks.items() if check['status']=='failed'],
            'checks':{name:tradeoff_checks[name] for name in METRICS}}
    return {'candidate_id':selection['selected']['candidate_id'], 'candidate_counts':screening,
        'screen_grid':{key:nominal['mesh'][key] for key in ('phases','strips')},
        'review_grid':{key:detailed['mesh'][key] for key in ('phases','strips')},
        'screening_result':selection['selected']['calculation'],
        'scenario_definitions':study['scenario_definitions'], 'scenarios':rows,
        'support_torsion_requirement':{'basis':'first_planet_gap', 'by_duty_segment':floors,
            'governing_label':governing['label'],
            'minimum_structure_n_m_per_rad':max(governing['minimum_for_angle_n_m_per_rad'],
                                               governing['minimum_for_stiffness_n_m_per_rad']),
            'provisional_target_n_m_per_rad':target_kz,
            'recheck_accepted':rows[-1]['accepted']},
        'target_grid_confirmation':{'scenario_id':rows[-1]['id'], 'phases':80, 'strips':25,
            'accepted':not unresolved and not failed and confirmation.summary['all_couplings_converged'],
            'failed_checks':failed, 'required_checks_missing':unresolved,
            'checks':{name:margins[name] for name in METRICS}},
        'wider_face_tradeoff':wider_tradeoff,
        'post_selection_geometric_comparison':{
            'reference_id':'COMPAct SSPG, a328689a2799f959efeab0588ea17ef347c4774c',
            'scope':'选型结束后的几何比较。未将独立方案的计算压力、温度或刚度当成公开样机的实测值。',
            'selected_stage':nominal['stage'], 'reference_stage':reference_stage,
            'face_width_difference_m':nominal['stage']['face_width_m']-reference_stage['face_width_m']},
        'physical_validation':False}


def plot_review(review, out, language):
    import matplotlib as mpl
    import matplotlib.pyplot as plt
    from robot_joint.figure_style import BLUE, RED, publication_settings, save_publication_figure

    labels = {
        'zh': ('MN8014 独立方案的齿面与结构裕量', '筛选\n网格', '加密\n网格',
               '单路径\n间隙', '支承\n柔化', '刚度目标\n含间隙', '峰值接触压力 (MPa)', '角误差预算 (°)', '设计限值'),
        'en': ('Flank and structural margins of the MN8014 design', 'Screening\ngrid', 'Refined\ngrid',
               'Single-path\ngap', 'Softer\nsupport', 'Target with\npath gap', 'Peak contact pressure (MPa)', 'Angle budget (°)', 'Design limit'),
    }[language]
    scenarios = review['scenarios']
    nominal = scenarios[0]['checks']
    coarse = review['screening_result']
    series = [
        ([coarse['maximum_contact_pressure_pa']/1e6] +
         [row['checks']['contact_pressure_pa']['actual']/1e6 for row in scenarios],
         nominal['contact_pressure_pa']['threshold']/1e6, labels[6]),
        ([math.degrees(coarse['maximum_angle_budget_rad'])] +
         [math.degrees(row['checks']['angle_budget_rad']['actual']) for row in scenarios],
         math.degrees(nominal['angle_budget_rad']['threshold']), labels[7]),
    ]
    with mpl.rc_context(publication_settings(language)):
        fig, axes = plt.subplots(1, 2, figsize=(11, 4.2), layout='constrained')
        for axis, (values, limit, measure) in zip(axes, series):
            positions = range(len(values))
            axis.bar(positions, values, color=[BLUE if value <= limit else RED for value in values], width=.57)
            axis.axhline(limit, color=RED, linestyle='--', label=labels[8])
            axis.set_xticks(positions, labels[1:6])
            axis.set_ylabel(measure)
            axis.set_ylim(0, 1.27*max(values+[limit]))
            axis.legend(loc='upper left')
            axis.grid(axis='y', alpha=.18)
            axis.set_axisbelow(True)
        save_publication_figure(fig, out/f'design_{language}', title=labels[0], language=language)
        plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--design-dir', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--plots', choices=('zh', 'en', 'both'))
    args = parser.parse_args()
    review = review_design(args.design_dir)
    args.output.mkdir(parents=True, exist_ok=True)
    _write(args.output/'review.json', review)
    if args.plots:
        for language in ('zh','en') if args.plots == 'both' else (args.plots,):
            plot_review(review, args.output, language)


if __name__ == '__main__':
    main()
