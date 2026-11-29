"""核对20 mm关节的轴向闭合和共用轴承座柔度，按原任务回填复算。"""
import argparse
from collections import defaultdict
from copy import deepcopy
import csv
import json
from pathlib import Path

import numpy as np

from robot_joint import PlanetaryStage, analyze_joint, constraint_margins
from robot_joint.axial_stack import AxialStack
from robot_joint.carrier_structure import CarrierStructure
from robot_joint.io import _write, export_joint


ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT/'examples/results/mn8014_structure'


def _read(path):
    return json.loads(path.read_text(encoding='utf-8'))


def _terms(*parts):
    """以具名尺寸合并各基准的代数项。"""
    out = defaultdict(float)
    for weight, expr in parts:
        for name, coefficient in ({expr:1} if isinstance(expr,str) else expr).items():
            out[name] += weight*coefficient
    return {name:value for name,value in out.items() if value}


def _at(terms, sizes):
    return sum(sizes[name]*weight for name,weight in terms.items())


def _assembly(drawing):
    stack = AxialStack(drawing['dimensions'], drawing['temperature_rises_k'])
    cover = {'case_joint':1}
    locating = _terms((1,cover),(1,'locating_face'))
    shaft_datum = _terms((1,locating),(1,'locating_offset'))
    near_centre = _terms((1,shaft_datum),(-1,'far_inner_width'),(-1,'inner_spacer'),(-.5,'near_inner_width'))
    far_centre = _terms((1,shaft_datum),(-.5,'far_inner_width'))
    near_outer_front = _terms((1,near_centre),(1,'near_outer_offset'),(-.5,'near_outer_width'))
    near_outer_back = _terms((1,near_centre),(1,'near_outer_offset'),(.5,'near_outer_width'))
    rear = _terms((1,near_centre),(-.5,'near_inner_width'),(-1,'shaft_shoulder'))
    chamber_rear = _terms((1,rear),(-1,'back_plate'))
    chamber_centre = _terms((1,chamber_rear),(-.5,'planet_chamber'))
    chamber_front = _terms((1,chamber_rear),(-1,'planet_chamber'))
    front = _terms((1,chamber_front),(-1,'front_plate'))
    planet = _terms((1,chamber_centre),(1,'planet_offset'))
    sun = _terms((1,chamber_centre),(1,'sun_offset'))
    ring = _terms((1,cover),(-1,'ring_to_cover'))
    sun_end = _terms((1,sun),(.5,'sun_width'))
    sun_start = _terms((1,sun),(-.5,'sun_width'))
    planet_end = _terms((1,planet),(.5,'planet_width'))
    planet_start = _terms((1,planet),(-.5,'planet_width'))
    ring_end = _terms((1,ring),(.5,'ring_width'))
    ring_start = _terms((1,ring),(-.5,'ring_width'))
    retainer = _terms((1,locating),(1,'cap_retainer'))
    output = _terms((1,shaft_datum),(1,'shaft_nose'))
    web_mid = _terms((1,cover),(.5,'cap_web_depth'))
    float_end = _terms((1,cover),(1,'floating_seat'))
    locations = {'motor_end':{'motor_projection':1}, 'front_plate_start':front,'chamber_start':chamber_front,
        'chamber_centre':chamber_centre,'chamber_end':chamber_rear,'rear_plate_end':rear,
        'planet_centre':planet,'sun_centre':sun,'ring_centre':ring,'cover_joint':cover,'end_cover_web_mid':web_mid,
        'float_bore_end':float_end,'near_outer_front':near_outer_front,'near_outer_back':near_outer_back,
        'near_bearing_centre':near_centre,'far_bearing_centre':far_centre,
        'locating_outer_ring_outboard':locating,'locating_inner_ring_outboard':shaft_datum,
        'retainer_end':retainer,'output_face':output}
    checks = {
        'motor_to_carrier':[_terms((1,front),(-1,'motor_projection'))],
        'cover_to_carrier':[_terms((1,cover),(-1,rear))],
        'near_bearing_to_carrier':[_terms((1,near_outer_front),(-1,rear))],
        'output_nose_from_retainer':[_terms((1,output),(-1,retainer))],
        'floating_end_reserve':[_terms((1,float_end),(-1,near_outer_back))],
        # 两段区间重叠长度为轴承、有效座孔长度和两端相对距离中的最小值。
        'floating_engagement':[{'near_outer_width':1},{'floating_seat':1},
            _terms((1,near_outer_back),(-1,cover)),_terms((1,float_end),(-1,near_outer_front))],
        'planet_to_plates':[_terms((1,planet_start),(-1,chamber_front)),
                            _terms((1,chamber_rear),(-1,planet_end))],
        'sun_to_plates':[_terms((1,sun_start),(-1,chamber_front)),
                         _terms((1,chamber_rear),(-1,sun_end))],
        'ring_full_face':[_terms((1,planet_start),(-1,ring_start)),_terms((1,ring_end),(-1,planet_end))],
        'sun_full_face':[_terms((1,planet_start),(-1,sun_start)),_terms((1,sun_end),(-1,planet_end))]}
    return stack,locations,checks


def axial_review(drawing):
    stack,locations,checks = _assembly(drawing)
    results = {}
    for name, candidates in checks.items():
        alternatives = [stack.evaluate(terms) for terms in candidates]
        governing = min(alternatives,key=lambda row:row['min']['value_mm'])
        lower = governing['min']['value_mm']
        threshold = drawing['minimum_clearance_mm'][name]
        results[name] = {'nominal_mm':min(row['nominal_mm'] for row in alternatives),'minimum_mm':lower,
            'required_mm':threshold,'margin_mm':lower-threshold,'passes':lower>=threshold,'controlling':governing}
    extents = {key:stack.evaluate(locations[key]) for key in ('output_face','retainer_end')}
    largest = max(extents.values(),key=lambda row:row['max']['value_mm'])
    maximum = largest['max']['value_mm']
    limit = drawing['axial_limit_mm']
    original = deepcopy(drawing)
    datum = original['dimensions']['case_joint']
    shift = drawing['previous_case_joint_mm']-datum['nominal_mm']
    datum['nominal_mm'] += shift
    datum['limits_mm'] = [value+shift for value in datum['limits_mm']]
    old_stack,old_locations,old_checks = _assembly(original)
    old_motor = old_stack.evaluate(old_checks['motor_to_carrier'][0])
    return {'station_terms':locations,'nominal_stations_mm':{k:_at(e,stack.nominal) for k,e in locations.items()},
        'clearances':results,'maximum_extent':largest,'required_envelope_mm':limit,
        'worst_envelope_mm':maximum,'worst_envelope_margin_mm':limit-maximum,
        'effective_face_width':stack.evaluate({'planet_width':1}),
        'previous_layout':{'nominal_envelope_mm':_at(old_locations['output_face'],old_stack.nominal),
                           'motor_to_carrier_minimum_mm':old_motor['min']['value_mm']},
        'all_passed':maximum<=limit and all(row['passes'] for row in results.values())}


def _config(base, drawing, review, sizes, case_id, stiffness_factor=1):
    config = deepcopy(base)
    config['case_id'] = case_id
    config['stage']['face_width_m'] = sizes['planet_width']/1000
    d = config['carrier_structure']
    z = {k:_at(e,sizes) for k,e in review['station_terms'].items()}
    seat = drawing['bearing_seat']
    d.update(plate_thickness_m=[sizes['front_plate']/1000,sizes['back_plate']/1000],
        gear_end_clearance_m=(sizes['planet_chamber']-sizes['planet_width'])/2000,
        motor_length_m=sizes['motor_projection']/1000,
        motor_end_clearance_m=(z['front_plate_start']-z['motor_end'])/1000,
        bearing_width_m=[sizes['near_inner_width']/1000,sizes['far_inner_width']/1000],
        bearing_spacer_m=sizes['inner_spacer']/1000,bearing_shoulder_m=sizes['shaft_shoulder']/1000,
        output_flange_m=sizes['shaft_nose']/1000,
        radial_bearing_stiffness_n_per_m=seat['rolling_element_radial_stiffness_n_per_m']*stiffness_factor,
        locating_bearing_stiffness_n_per_m=seat['rolling_element_axial_stiffness_n_per_m'],
        bearing_seat={name:seat[name] for name in ('root_radius_m','sleeve_od_m','web_width_m','web_count')})
    d['bearing_seat'].update(web_depth_m=sizes['cap_web_depth']/1000,
        near_centre_from_web_m=(z['near_bearing_centre']-z['end_cover_web_mid'])/1000)
    pins = config['planet_support']['pins']
    pins['support_span_m'] = (sizes['planet_chamber']+(sizes['front_plate']+sizes['back_plate'])/2)/1000
    frame = CarrierStructure(PlanetaryStage(**config['stage']),d,pins)
    expected = [z['output_face'],z['near_bearing_centre'],z['far_bearing_centre'],z['end_cover_web_mid']]
    actual = np.array([frame.layout['output_z_m'],*frame.layout['bearing_centres_z_m'],
                       frame.layout['bearing_cover_web_z_m']])*1000 + z['chamber_centre']
    if not np.allclose(actual,expected,atol=1e-8,rtol=0):
        raise RuntimeError('梁系轴承、端盖或输出坐标与装配尺寸链不一致')
    config['bearings'].update(spacing_m=frame.layout['bearing_spacing_m'],
        load_offset_m=frame.layout['bearing_load_offset_m'])
    return config,frame


def _summary(name, joint, frame, required):
    checks = constraint_margins(joint)
    c_seat = frame.bearing_seat_compliance
    c_inner = frame.bearing_internal_compliance
    differential = np.array([1,0,-1,0,0])
    distance = frame.layout['bearing_spacing_m']
    rows = []
    for case in joint.cases:
        reactions = case['bearing_reactions']
        state = case['sharing']
        rows.append({'label':case['label'],'reaction_vectors_n':reactions['reaction_vectors_n'],
            'outer_seat_displacement_m':reactions.get('seat_displacement_from_rigid_cover_m',[0.]*5),
            'misalignment_m':state['coupling']['misalignment_m'],'load_share_factor':state['load_share_factor'],
            'torque_residual_n_m':state['diagnostics']['output_torque_balance_n_m'],
            'path_residual_m':state['coupling']['path_residual_m'],
            'beam_equilibrium_residual_relative':case['support']['free_dof_residual_rel']})
    failed = [key for key,row in checks.items() if row['status']=='failed']
    missing = [key for key in required if checks[key]['status'] not in ('passed','failed')]
    return {'id':name,'layout':frame.layout,'effective_face_width_m':joint.inputs['stage']['face_width_m'],
        'seat_compliance_m_per_n':c_seat,'bearing_compliance_m_per_n':c_inner,
        'combined_single_station_radial_stiffness_n_per_m':1/np.diag(c_seat+c_inner)[[0,2]],
        'seat_only_tilt_stiffness_n_m_per_rad':distance**2/float(differential @ c_seat @ differential)
            if frame.has_bearing_seat else None,
        'combined_tilt_stiffness_n_m_per_rad':distance**2/float(differential @ (c_seat+c_inner) @ differential),
        'structure_torsional_stiffness_n_m_per_rad':frame.equal_share_torsional_stiffness_n_m_per_rad,
        'checks':checks,'checks_passed':not failed and not missing and joint.summary['all_couplings_converged'],
        'failed_checks':failed, 'missing_checks':missing, 'duties':rows}


def run(out, drawing_path, *, phases=80, strips=25, raw=False):
    drawing = _read(drawing_path)
    review = axial_review(drawing)
    out.mkdir(parents=True,exist_ok=True)
    _write(out/'drawing_inputs.json',drawing)
    _write(out/'axial_stack.json',review)
    _write(out/'coupled_results.json',{'status':'not_evaluated','scenarios':[]})
    if not review['all_passed']:
        raise ValueError('轴向尺寸链未闭合，控制项已经写入axial_stack.json')
    base = _read(BASE/'input_20mm.json')
    base['mesh'].update(phases=phases,strips=strips)
    required = _read(ROOT/'examples/mn8014_design_requirements.json')['required_checks']
    nominal = {name:dims['nominal_mm'] for name,dims in drawing['dimensions'].items()}
    dimension_stack = AxialStack(drawing['dimensions'],drawing['temperature_rises_k'])
    corners = (review['clearances']['motor_to_carrier']['controlling']['min'],review['maximum_extent']['max'])
    tight_motor,long_stack = (dict(corner['actual_dimensions_mm'],planet_width=
        drawing['dimensions']['planet_width']['limits_mm'][0]*
        dimension_stack.thermal_factor('planet_width',corner['temperature_rise_k'])) for corner in corners)
    lower_factor = drawing['bearing_seat']['lower_radial_stiffness_factor']
    if not 0 < lower_factor < 1:
        raise ValueError('降刚度情景的刚度系数须在0与1之间')
    scenarios = [('nominal_rigid',nominal,1),('nominal_flexible',nominal,1),
        ('minimum_motor_clearance',tight_motor,1),('maximum_envelope',long_stack,1),
        ('reduced_rolling_stiffness',tight_motor,lower_factor)]
    previous = _read(BASE/'comparison.json')['cases'][1]
    result = {'status':'completed','mesh_grid':{'phases':phases,'strips':strips},'physical_validation':False,
        'previous_peak_pressure_pa':previous['checks']['contact_pressure_pa']['actual'],'scenarios':[]}
    for name,sizes,factor in scenarios:
        config,frame = _config(base,drawing,review,sizes,'mn8014_20mm_'+name,factor)
        if name == 'nominal_rigid':
            config['carrier_structure'].pop('bearing_seat')
            frame = CarrierStructure(PlanetaryStage(**config['stage']),config['carrier_structure'],
                                     config['planet_support']['pins'])
        joint = analyze_joint(config)
        result['scenarios'].append({**_summary(name,joint,frame,required),
            'rolling_element_radial_factor':factor,'actual_dimensions_mm':sizes,'input_file':name+'.json'})
        _write(out/(name+'.json'),joint.inputs)
        if raw:
            export_joint(joint,out/name)
    _write(out/'coupled_results.json',result)
    with (out/'station_coordinates.csv').open('w',encoding='utf-8-sig',newline='') as stream:
        writer = csv.writer(stream,lineterminator='\n')
        writer.writerow(['station','nominal_z_mm_from_motor_mount'])
        writer.writerows(review['nominal_stations_mm'].items())
    return review,result


def plot_review(review, result, out, language):
    import matplotlib as mpl
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle
    from robot_joint.figure_style import BLUE, RED, publication_settings, save_publication_figure

    title, station_axis, gap_axis, margin_names, stiffness_axis, bearing_names, pressure_axis, scenario_names = {
        'zh': ('20 mm关节的尺寸闭合与轴承座复算','距电机安装面 (mm)','尺寸闭合余量 (mm)',
            ['原布置电机间隙','调整后电机间隙','架板至端盖','浮动外圈支承','总长'],
            '单站径向刚度 (MN/m)',['近齿轮端','近输出端'],'峰值齿面压力 (MPa)',
            ['刚性座','柔性座','最小电机间隙','最大总长','低轴承刚度']),
        'en': ('Stack-up and bearing seat analysis of the 20 mm joint','Distance from motor mount (mm)',
            'Margin to specified limit (mm)',['Original motor gap','Revised motor gap','Carrier to cover',
            'Floating ring engagement','Overall length'],'Single-station radial stiffness (MN/m)',
            ['Gear side','Output side'],'Peak flank pressure (MPa)',
            ['Rigid seat','Flexible seat','Min. motor gap','Max. length','Lower bearing stiffness'])
    }[language]
    stations = review['nominal_stations_mm']
    clearances = review['clearances']
    names = ('motor_to_carrier','cover_to_carrier','floating_engagement')
    margins = [review['previous_layout']['motor_to_carrier_minimum_mm']-
               clearances['motor_to_carrier']['required_mm']]
    margins += [clearances[key]['margin_mm'] for key in names]+[review['worst_envelope_margin_mm']]
    cases = result['scenarios']
    pressure_key = 'contact_pressure_pa'
    with mpl.rc_context(publication_settings(language)):
        fig, axes = plt.subplots(2,2,figsize=(11.3,6.9),layout='constrained')
        section, gap, stiffness, pressure = axes.ravel()
        blocks = [(0,stations['motor_end'],.6,'#a3adb7'),
                  (stations['front_plate_start'],stations['chamber_start'],.58,BLUE),
                  (stations['chamber_start'],stations['chamber_end'],.44,'#91b6d2'),
                  (stations['chamber_end'],stations['rear_plate_end'],.58,BLUE),
                  (stations['cover_joint'],stations['retainer_end'],.37,'#d9858f'),
                  (stations['retainer_end'],stations['output_face'],.22,RED)]
        for a,b,height,color in blocks:
            section.add_patch(Rectangle((a,.17),b-a,height,color=color))
        section.text(16,.45,'电机' if language=='zh' else 'Motor',ha='center',va='center')
        section.text(stations['chamber_centre'],.39,'行星轮腔' if language=='zh' else 'Planet chamber',
                     ha='center',va='center')
        b,z = stations['cover_joint'],stations['output_face']
        section.annotate(f'B  {b:.2f}',xy=(b,.57),xytext=(b-11,.88),color=RED,
                         arrowprops={'arrowstyle':'-','color':RED})
        section.annotate(f'{z:.2f}',xy=(z,.37),xytext=(z-8,.73),color=RED,
                         arrowprops={'arrowstyle':'-','color':RED})
        section.set_xlim(0,review['required_envelope_mm']+1)
        section.set_ylim(0,1)
        section.set_yticks([])
        section.spines['left'].set_visible(False)
        section.set_xlabel(station_axis)
        gap.barh(np.arange(len(margins)),margins,color=[RED if m<0 else BLUE for m in margins])
        gap.axvline(0,color='#384553',linewidth=.8)
        gap.set_xlabel(gap_axis)
        gap.set_yticks(np.arange(len(margins)),margin_names)
        gap.invert_yaxis()
        rigid, flexible = (np.asarray(row['combined_single_station_radial_stiffness_n_per_m'])/1e6
                           for row in cases[:2])
        stiffness.bar(np.arange(2)-.18,rigid,.32,color=BLUE,label=scenario_names[0])
        stiffness.bar(np.arange(2)+.18,flexible,.32,color=RED,label=scenario_names[1])
        stiffness.set_ylabel(stiffness_axis)
        stiffness.set_xticks(np.arange(2),bearing_names)
        stiffness.set_ylim(0,30)
        stiffness.legend(loc='upper right')
        values = [row['checks'][pressure_key]['actual']/1e6 for row in cases]
        for i,value in enumerate(values):
            pressure.scatter(value,i,s=36,color=BLUE if i==0 else RED)
        limit = cases[0]['checks'][pressure_key]['threshold']/1e6
        pressure.axvline(limit,color=RED,linestyle='--')
        pressure.set_xlim(min(values+[limit])-.7,max(values+[limit])+.6)
        pressure.set_xlabel(pressure_axis)
        pressure.set_yticks(np.arange(len(cases)),scenario_names)
        pressure.invert_yaxis()
        gap.grid(axis='x',alpha=.17)
        pressure.grid(axis='x',alpha=.17)
        stiffness.grid(axis='y',alpha=.17)
        save_publication_figure(fig,out/f'assembly_{language}',title=title,language=language)
        plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--drawing',type=Path,default=ROOT/'examples/mn8014_assembly.json')
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--phases',type=int,default=80)
    parser.add_argument('--strips',type=int,default=25)
    parser.add_argument('--plots',choices=('zh','en','both'))
    parser.add_argument('--raw',action='store_true')
    args = parser.parse_args()
    review,result = run(args.output,args.drawing,phases=args.phases,strips=args.strips,raw=args.raw)
    if args.plots:
        for language in ('zh','en') if args.plots=='both' else (args.plots,):
            plot_review(review,result,args.output,language)
    print(json.dumps({'轴向包络上界mm':review['worst_envelope_mm'],'闭合通过':review['all_passed'],
        '方案':[{name:row[name] for name in ('id','checks_passed','failed_checks')}
                for row in result['scenarios']]},ensure_ascii=False))


if __name__ == '__main__':
    main()
