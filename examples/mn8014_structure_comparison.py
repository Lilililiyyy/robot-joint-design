"""从双板行星架尺寸复算MN8014的16/20 mm方案，保存逐运行点、逐行星回填结果。"""
import argparse
from copy import deepcopy
import csv
import json
from pathlib import Path

import numpy as np

from robot_joint import PlanetaryStage, analyze_joint, constraint_margins
from robot_joint.analysis import _prepare_transmission
from robot_joint.carrier_structure import CarrierStructure
from robot_joint.gears import coupled_planet_contacts
from robot_joint.io import _write, export_joint


ROOT = Path(__file__).resolve().parents[1]
DESIGN = ROOT/'examples/results/mn8014_design'
PREFIX = 'mn8014_structure'


def _read(path):
    return json.loads(path.read_text(encoding='utf-8'))


def _config(base, parameters, face, phases, strips):
    config = deepcopy(base)
    config['case_id'] = f'{PREFIX}_{face}mm'
    config['stage']['face_width_m'] = face/1000
    config['mesh'].update(phases=phases, strips=strips)
    config.pop('support')
    dimensions = deepcopy(parameters['carrier_structure'])
    config['carrier_structure'] = dimensions
    pins = config['planet_support']['pins']
    pins['support_span_m'] = face/1000+2*dimensions['gear_end_clearance_m']+dimensions['plate_thickness_m']
    structure = CarrierStructure(PlanetaryStage(**config['stage']),dimensions,pins)
    rating = parameters['output_bearing']['rating']
    if any(segment['output_wrench'][2] for segment in config['duty_segments']):
        raise ValueError('本目录选型参数仅用于无轴向力的比较工况')
    config['bearings'] = {'spacing_m':structure.layout['bearing_spacing_m'],
        'load_offset_m':structure.layout['bearing_load_offset_m'], 'ratings':[rating,rating]}
    return config, structure


def _torque_difference(config, structure, step):
    stage, _, _, sharing, _ = _prepare_transmission(config)
    controlling = max(config['duty_segments'], key=lambda segment: abs(segment['output_torque_n_m']))
    torque = controlling['output_torque_n_m']
    if not 0 < step < abs(torque):
        raise ValueError('扭矩扰动须为正且不跨越工作面')
    angles = []
    for perturbation in (-step, step):
        wrench = list(controlling['output_wrench'])
        wrench[5] = torque+perturbation
        solution, _ = coupled_planet_contacts(stage,wrench[5],sharing,config['mesh'],
                                              structural_load=structure.for_wrench(wrench))
        angles.append(solution['output_elastic_twist_rad'])
    return {'label':controlling['label'], 'center_torque_n_m':torque, 'torque_step_n_m':step,
        'elastic_angles_rad':angles, 'output_incremental_stiffness_n_m_per_rad':2*step/(angles[1]-angles[0])}


def run(output, *, phases=80, strips=25, raw=False, parameters_path=None, first_path_gap_um=0, torque_step=.1):
    base = _read(DESIGN/'selected_input.json')
    requirements = _read(DESIGN/'requirements.json')
    parameters = _read(parameters_path or ROOT/'examples/mn8014_structure.json')
    output.mkdir(parents=True, exist_ok=True)
    _write(output/'structure_input.json', parameters)
    if not np.isfinite(first_path_gap_um) or first_path_gap_um < 0:
        raise ValueError('首路径间隙必须是非负有限值，单位μm')
    result = {'cases':[], 'mesh_grid':{'phases':phases, 'strips':strips},
              'first_path_gap_m':first_path_gap_um*1e-6, 'physical_validation':False}
    rows = []
    for face in (16,20):
        config, structure = _config(base, parameters, face, phases, strips)
        if first_path_gap_um:
            gaps = [first_path_gap_um*1e-6]+[0.]*(config['stage']['planet_count']-1)
            config['load_sharing'].update(positive_path_gaps_m=gaps, negative_path_gaps_m=gaps)
        joint = analyze_joint(config)
        _write(output/f'input_{face}mm.json', joint.inputs)
        _write(output/f'layout_{face}mm.json', {'coordinates':'原点为齿宽几何中面，+z由电机指向输出端',
            'layout':structure.layout, 'nodes_xyz_m':structure.nodes_m, 'beam_connections':structure.elements})
        checks = constraint_margins(joint)
        package = requirements['package']
        stage = joint.inputs['stage']
        record = {'face_width_mm':face, 'layout':structure.layout,
            'gear_tip_radii_m':{
                'sun':joint.geometry['sun_radius_m']+stage['module_m'],
                'planet':joint.geometry['planet_radius_m']+stage['module_m'],
                'ring':joint.geometry['ring_radius_m']-stage['module_m']},
            'structure_equal_share_stiffness_n_m_per_rad':structure.equal_share_torsional_stiffness_n_m_per_rad,
            'port_compliance_non_torsional':structure.external_displacement[structure.port:structure.port+5],
            'additional_path_compliance_m_per_n':{
                'positive':structure.by_direction[1]['compliance'],
                'negative':structure.by_direction[-1]['compliance']},
            'diameter_margin_m':package['max_outer_diameter_m']-structure.layout['outer_diameter_m'],
            'axial_margin_m':package['max_axial_stack_m']-structure.layout['axial_length_m'],
            'checks':checks, 'task':[]}
        record['checks_failed'] = [name for name,item in checks.items() if item['status']=='failed']
        record['checks_missing'] = [name for name in requirements['required_checks']
                                    if checks[name]['status'] not in ('passed','failed')]
        record['passes_documented_checks'] = (not record['checks_failed'] and not record['checks_missing']
            and min(record['diameter_margin_m'],record['axial_margin_m']) >= 0
            and joint.summary['all_couplings_converged'])
        if torque_step:
            record['incremental_stiffness_check'] = _torque_difference(config,structure,torque_step)
        for input_segment, case in zip(config['duty_segments'],joint.cases):
            sharing, feedback = case['sharing'],case['support']
            torq = input_segment['output_torque_n_m']
            item = {'label':case['label'], 'output_torque_n_m':torq,
                'output_speed_rad_s':input_segment['output_speed_rad_s'],
                'load_share_factor':sharing['load_share_factor'],
                'output_stiffness_n_m_per_rad':case['precision']['output_torsional_stiffness_n_m_per_rad'],
                'angle_budget_rad':case['precision']['deterministic_worst_case_error_rad'],
                'load_port_bearing_reactions':case['bearing_reactions']['reaction_vectors_n'],
                'numerical_checks':{'torque_residual_n_m':sharing['diagnostics']['output_torque_balance_n_m'],
                    'path_residual_m':sharing['coupling']['path_residual_m'],
                    'gauge_torque_residual_n_m':feedback['output_gauge_torque_residual_n_m'],
                    'free_dof_residual_rel':feedback['free_dof_residual_rel']}, 'planets':[]}
            for j, (force,axis) in enumerate(zip(sharing['tangential_forces_n'],feedback['planet_axis_slope_xy_rad'])):
                sp, pr = (case['contacts'][key][j] for key in ('sun_planet','planet_ring'))
                planet = {'planet_index':j+1, 'tangential_force_n':force,
                    'axis_dx_dz_rad':axis[0], 'axis_dy_dz_rad':axis[1],
                    'sun_planet_gap_lead_m':float(sp.inputs['misalignment_m']),
                    'planet_ring_gap_lead_m':float(pr.inputs['misalignment_m']),
                    'sun_planet_peak_pa':sp.summary['max_pressure_pa'],
                    'planet_ring_peak_pa':pr.summary['max_pressure_pa']}
                item['planets'].append(planet)
                rows.append({'face_width_mm':face, 'duty':case['label'], **planet})
            record['task'].append(item)
        if raw:
            export_joint(joint, output/f'full_{face}mm')
        result['cases'].append(record)
    _write(output/'comparison.json', result)
    with (output/'planet_alignment.csv').open('w',encoding='utf-8-sig',newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=tuple(rows[0]), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
    return result


def plot_comparison(result, out, language, parameters):
    import matplotlib as mpl
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Rectangle
    from robot_joint.figure_style import BLUE, RED, publication_settings, save_publication_figure

    title, axis_z, axis_r, axis_work, axis_p, axis_planet, axis_e, duties, motor_name, sp, pr, limit = {
        'zh': ('MN8014 结构尺寸与载荷回填比较', '轴向位置 (mm)', '径向位置 (mm)',
               '相同任务段', '峰值齿面压力 (MPa)', '行星编号（+18 N·m）', '有符号齿宽错位 (µm)',
               ['正向','反向','保持','回驱'],'电机','太阳轮–行星轮','行星轮–内齿圈','压力限值'),
        'en': ('MN8014 structural layouts and coupled load comparison', 'Axial position (mm)', 'Radial position (mm)',
               'Matched duty segments', 'Peak tooth contact pressure (MPa)', 'Planet index at +18 N·m',
               'Signed end-to-end normal gap (µm)', ['Forward','Reverse','Hold','Backdrive'],
               'Motor','Sun–planet','Planet–ring','Pressure limit'),
    }[language]
    records = result['cases']
    dimensions = parameters['carrier_structure']
    plate_half = dimensions['plate_thickness_m']*500
    motor_radius = dimensions['motor_od_m']*500
    bearing_width = dimensions['bearing_width_m']*1000
    with mpl.rc_context(publication_settings(language)):
        fig, axes = plt.subplots(2, 2, figsize=(11.2,7.1), layout='constrained')
        side, plan, misalignment, pressure = axes.ravel()
        for record, color, flip in zip(records,(BLUE,RED),(1,-1)):
            b, layout = record['face_width_mm'], record['layout']
            root = layout['housing_root_z_m']*1000
            end = layout['output_z_m']*1000
            case_r = layout['outer_diameter_m']*500
            origin = -root
            # 以各案安装端面为轴向零点，图中上下半图分别是两案。
            side.plot([0,end-root],[flip*case_r]*2,color=color,linewidth=1.2)
            side.add_patch(Rectangle((0,0),dimensions['motor_length_m']*1000,flip*motor_radius,
                                     color='#aab3bc',alpha=.38))
            side.add_patch(Rectangle((origin-b/2,0),b,flip*(case_r-9),color=color,alpha=.18))
            for center in layout['plates_centre_z_m']:
                side.add_patch(Rectangle((center*1000+origin-plate_half,0),2*plate_half,
                    flip*layout['carrier_max_od_m']*500,color=color,alpha=.75))
            for center in layout['bearing_centres_z_m']:
                ri, ro = dimensions['shaft_od_m']*500, dimensions['bearing_od_m']*500
                side.add_patch(Rectangle((center*1000+origin-bearing_width/2,flip*ri),bearing_width,
                                         flip*(ro-ri),fill=False,edgecolor=color))
            side.annotate(f'{b} mm / {end-root:.2f} mm',(end-root,flip*(case_r-4)),ha='right',va='center',color=color)
            side.plot([end-root,end-root],[0,flip*22],color=color,linestyle='--')
            forward = record['task'][0]['planets']
            for key, label, marker in (('sun_planet_gap_lead_m',sp,'o'),('planet_ring_gap_lead_m',pr,'s')):
                ix = [p['planet_index'] for p in forward]
                misalignment.plot(ix,[p[key]*1e6 for p in forward],marker=marker,
                                  linestyle='-' if marker=='o' else '--',color=color,label=f'{b} mm {label}')
            peaks = [max(max(p['sun_planet_peak_pa'],p['planet_ring_peak_pa']) for p in task['planets'])/1e6
                     for task in record['task']]
            pressure.bar(np.arange(len(duties))+.16*(-flip),peaks,.28,color=color,label=f'{b} mm')
        side.text(15,14,motor_name,ha='center',color='#313d4b')
        side.axhline(0,color='#9da8b3')
        x_max = max(r['layout']['axial_length_m'] for r in records)*1000
        y_max = max(r['layout']['outer_diameter_m'] for r in records)*530
        side.set(xlim=(-1,x_max+3),ylim=(-y_max-2,y_max+2),xlabel=axis_z,ylabel=axis_r)
        layout = records[-1]['layout']
        gears = {name:radius*1000 for name,radius in records[-1]['gear_tip_radii_m'].items()}
        for radius, color, linestyle in ((layout['outer_diameter_m']*500,'#697581','-'),
            (gears['ring'],'#697581','--'), (layout['carrier_max_od_m']*500,BLUE,':'), (gears['sun'],'#697581','-')):
            plan.add_patch(Circle((0,0),radius,fill=False,edgecolor=color,linestyle=linestyle,linewidth=.8))
        for j, (pc,tc) in enumerate(zip(layout['planet_centres_xy_m'],layout['tie_centres_xy_m']),1):
            xy = np.array(pc)*1000
            plan.add_patch(Circle(xy,gears['planet'],fill=False,edgecolor=BLUE))
            plan.text(*xy,f'P{j}',ha='center',va='center',color=BLUE)
            plan.add_patch(Circle(np.array(tc)*1000,dimensions['tie_diameter_m']*500,
                                  facecolor=RED,edgecolor=RED,alpha=.34))
        plan.set(xlim=(-y_max,y_max),ylim=(-y_max,y_max),xlabel='x (mm)',ylabel='y (mm)',aspect='equal')
        low, high = misalignment.dataLim.intervaly
        gap_range = max(high-low, 1.)
        misalignment.set_ylim(low-.20*gap_range,high+.85*gap_range)
        misalignment.set(xlabel=axis_planet,ylabel=axis_e,xticks=[1,2,3])
        misalignment.legend(loc='upper center',ncol=2)
        pressure.axhline(records[0]['checks']['contact_pressure_pa']['threshold']/1e6,color='#353e47',
                         linestyle='--',label=limit)
        pressure.margins(y=.22)
        pressure.set(xlabel=axis_work,ylabel=axis_p,xticks=np.arange(len(duties)),xticklabels=duties)
        pressure.legend(loc='upper right',ncol=3)
        for axis in (misalignment,pressure):
            axis.set_axisbelow(True)
            axis.grid(axis='y',alpha=.2)
        save_publication_figure(fig,out/f'comparison_{language}',title=title,language=language)
        plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--parameters', type=Path)
    parser.add_argument('--phases', type=int, default=80)
    parser.add_argument('--strips', type=int, default=25)
    parser.add_argument('--first-path-gap-um', type=float, default=0.)
    parser.add_argument('--torque-step', type=float, default=.1, help='峰值载荷处的扭矩中心差分步长N·m，0跳过')
    parser.add_argument('--plots', choices=('zh','en','both'))
    parser.add_argument('--raw', action='store_true', help='另存入选模型的完整接触数组')
    args = parser.parse_args()
    result = run(args.output,phases=args.phases,strips=args.strips,raw=args.raw,parameters_path=args.parameters,
                 first_path_gap_um=args.first_path_gap_um,torque_step=args.torque_step)
    if args.plots:
        for language in ('zh','en') if args.plots=='both' else (args.plots,):
            plot_comparison(result,args.output,language,_read(args.output/'structure_input.json'))
    for case in result['cases']:
        print(case['face_width_mm'], case['passes_documented_checks'], case['checks_failed'])


if __name__ == '__main__':
    main()
