"""验收20 mm方案单台样件在20 °C的实装尺寸，通过后回填原四段工况。"""
import argparse
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from examples.mn8014_assembly_review import ROOT, _assembly, _config, _read, _summary
from robot_joint import analyze_joint
from robot_joint.axial_stack import AxialStack
from robot_joint.io import _write


DRAWING = ROOT/'examples/mn8014_assembly.json'
NOMINAL = ROOT/'examples/results/mn8014_assembly'
DRAWING_REVISION = 'mn8014_assembly_v0.8.1'
DATUM_CONVENTION = 'MN8014_A_B_C_Z+'
SIGNED_DIMENSIONS = {'locating_offset','near_outer_offset','planet_offset','sun_offset'}
ROUNDING_MM = 1e-12


def _finite(value, name):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError(name+'需要有限数值')
    return float(value)


def _text(value, name):
    if not isinstance(value,str) or not value.strip():
        raise ValueError(name+'需要非空文字')


def _measurements(document, drawing):
    fields = {'schema_version','specimen_id','data_kind','source_ref','drawing_revision','datum_convention',
              'measurement_temperature_c','reference_temperature_c','temperature_correction_ref','dimensions'}
    if not isinstance(document,dict) or set(document) != fields:
        raise ValueError('样件文件缺少必要字段或包含未知字段')
    if type(document['schema_version']) is not int or document['schema_version'] != 1:
        raise ValueError('不支持此实装数据版本')
    if document['drawing_revision'] != DRAWING_REVISION or document['datum_convention'] != DATUM_CONVENTION:
        raise ValueError('图样版本或A/B/C坐标约定与20 mm方案不一致')
    for key in ('specimen_id','source_ref'):
        _text(document[key],key)
    if document['data_kind'] not in ('synthetic','measured'):
        raise ValueError('data_kind须注明synthetic或measured')
    temperature = _finite(document['measurement_temperature_c'],'测量温度')
    reference = _finite(document['reference_temperature_c'],'参考温度')
    if reference != 20 or reference != drawing['reference_temperature_c']:
        raise ValueError('本入口须使用20 °C参考尺寸')
    correction = document['temperature_correction_ref']
    if temperature != reference or correction is not None:
        _text(correction,'温度归算来源')
    dimensions = document['dimensions']
    if not isinstance(dimensions,dict) or set(dimensions)-set(drawing['dimensions']):
        raise ValueError('尺寸记录包含未知尺寸或格式错误')
    sizes = {}
    for name, row in dimensions.items():
        if row is None:
            continue
        required = {'value_mm','uncertainty_mm'}
        if (not isinstance(row,dict) or required-set(row) or set(row)-required-{'source_ref'}):
            raise ValueError('每项尺寸须提供读数及绝对不确定度：'+name)
        if 'source_ref' in row:
            _text(row['source_ref'],name+'的记录来源')
        value = _finite(row['value_mm'],name)
        uncertainty = _finite(row['uncertainty_mm'],name+'的不确定度')
        if uncertainty < 0 or (name not in SIGNED_DIMENSIONS and value-uncertainty <= 0):
            raise ValueError('不确定度须非负，长度区间须为正：'+name)
        sizes[name] = {'nominal_mm':value,'limits_mm':[value-uncertainty,value+uncertainty]}
    return AxialStack(sizes,{})


def _decide(low, high, *, lower=None, upper=None):
    """以整段测量区间判定，边界比较仅补偿浮点运算尾差。"""
    if low is None:
        return 'remeasure'
    if ((lower is not None and high < lower-ROUNDING_MM)
            or (upper is not None and low > upper+ROUNDING_MM)):
        return 'fail'
    if ((lower is None or low >= lower-ROUNDING_MM)
            and (upper is None or high <= upper+ROUNDING_MM)):
        return 'pass'
    return 'remeasure'


def _merge_status(rows):
    statuses = {row['status'] for row in rows}
    return 'fail' if 'fail' in statuses else 'remeasure' if 'remeasure' in statuses else 'pass'


def _closure(stack, expressions, relation, limit):
    parts = []
    for terms in expressions:
        missing = sorted(terms.keys()-stack.nominal.keys())
        value = low = high = None
        if not missing:
            interval = stack.evaluate(terms)
            value,low,high = interval['nominal_mm'],interval['min']['value_mm'],interval['max']['value_mm']
        verdict = _decide(low,high,lower=limit if relation=='>=' else None,upper=limit if relation=='<=' else None)
        parts.append({'terms':terms,'value_mm':value,'minimum_mm':low,'maximum_mm':high,
                      'missing_dimensions':missing,'status':verdict})
    # 净距取各端最小值，总长取输出端面与止挡最大值。共用尺寸在各端先代数合并。
    combine = min if relation=='>=' else max
    values = {k:None if any(part[k] is None for part in parts) else combine(part[k] for part in parts)
              for k in ('value_mm','minimum_mm','maximum_mm')}
    return {**values,'relation':relation,'limit_mm':limit,'status':_merge_status(parts),'components':parts}


def inspect_measurement(measurement, drawing):
    """用同一图样和实装参考尺寸区间审查加工尺寸与功能闭合。"""
    measured = _measurements(measurement,drawing)
    _,locations,closure_terms = _assembly(drawing)
    dimension_checks = {}
    for name,dims in drawing['dimensions'].items():
        low_limit,high_limit = dims['limits_mm']
        value,low,high,*_ = measured.dimensions.get(name,(None,None,None))
        dimension_checks[name] = {'value_mm':value,'minimum_mm':low,'maximum_mm':high,
            'lower_limit_mm':low_limit,'upper_limit_mm':high_limit,
            'status':_decide(low,high,lower=low_limit,upper=high_limit)}
    checks = {name:_closure(measured,terms,'>=',drawing['minimum_clearance_mm'][name])
              for name,terms in closure_terms.items()}
    overall = _closure(measured,[locations['output_face'],locations['retainer_end']],
                       '<=',drawing['axial_limit_mm'])
    status = _merge_status([*dimension_checks.values(),*checks.values(),overall])
    return {'status':status,'measurement':measurement,'physical_validation':False,
        'missing_dimensions':sorted(drawing['dimensions'].keys()-measured.nominal.keys()),
        'dimension_checks':dimension_checks,'checks':checks,'overall_length':overall,
        'replay':{'status':'skipped' if status!='pass' else 'not_started'}}


def _replay(report, drawing):
    config = _read(NOMINAL/'nominal_flexible.json')
    baseline = next(row for row in _read(NOMINAL/'coupled_results.json')['scenarios']
                    if row['id']=='nominal_flexible')
    required = _read(ROOT/'examples/mn8014_design_requirements.json')['required_checks']
    sizes = {key:row['value_mm'] for key,row in report['measurement']['dimensions'].items()}
    _,locations,_ = _assembly(drawing)
    specimen = report['measurement']['specimen_id']
    commands,frame = _config(config,drawing,{'station_terms':locations},sizes,'mn8014_20mm_as_built_'+specimen)
    joint = analyze_joint(commands)
    replay = _summary(specimen,joint,frame,required)
    baseline_duties = baseline['duties']
    if (len(joint.cases)!=4 or [row['label'] for row in replay['duties']] !=
            [row['label'] for row in baseline_duties]):
        raise RuntimeError('回填工况与原名义四段工况不一致')
    for current,nominal,case in zip(replay['duties'],baseline_duties,joint.cases):
        current['peak_contact_pressure_pa'] = max(
            mesh.summary['max_pressure_pa'] for group in case['contacts'].values() for mesh in group)
        current['output_torsional_stiffness_n_m_per_rad'] = (
            case['precision']['output_torsional_stiffness_n_m_per_rad'])
        current['nominal_misalignment_m'] = nominal['misalignment_m']
        current['delta_misalignment_m'] = {key:np.asarray(values)-np.asarray(nominal['misalignment_m'][key])
                                          for key,values in current['misalignment_m'].items()}
    fields = ('contact_pressure_pa','minimum_output_torsional_stiffness_n_m_per_rad','angle_budget_rad')
    comparison = {}
    for key in fields:
        reference = baseline['checks'][key]['actual']
        actual = replay['checks'][key]['actual']
        comparison[key] = {'nominal':reference,'as_built':actual,'delta':actual-reference}
    return {**replay,'status':'completed','joint_input':joint.inputs,
            'nominal_comparison':comparison,'baseline_revision':DRAWING_REVISION}


def _save(path, report):
    """替换单份报告，避免半写入留下旧验收结论。"""
    with TemporaryDirectory(dir=path.parent,prefix='.as_built_') as temporary:
        scratch = Path(temporary)/path.name
        _write(scratch,report)
        scratch.replace(path)


def run(measurement_path, drawing_path, output_path):
    measurement_path,drawing_path,output_path = map(Path,(measurement_path,drawing_path,output_path))
    path = output_path/'report.json'
    if path.resolve() in (measurement_path.resolve(),drawing_path.resolve()):
        raise ValueError('实装报告路径与输入文件相同')
    output_path.mkdir(parents=True,exist_ok=True)
    report = {'status':'input_error','replay':{'status':'not_started'}}
    try:
        drawing = _read(drawing_path)
        report = inspect_measurement(_read(measurement_path),drawing)
        _save(path,report)
        if report['status']=='pass':
            report['replay'] = _replay(report,drawing)
            _save(path,report)
    except (KeyError,TypeError,ValueError,RuntimeError,OSError) as error:
        report['replay'] = {'status':'error','message':str(error)}
        _save(path,report)
        raise
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--measurement',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    try:
        report = run(args.measurement,DRAWING,args.output)
    except (KeyError,TypeError,ValueError,RuntimeError,OSError) as error:
        parser.exit(2,f'{error}\n')
    print(json.dumps({'尺寸判定':report['status'],'原工况复算':report['replay']['status']},ensure_ascii=False))
    if report['status']=='remeasure':
        return 3
    return 0 if report['status']=='pass' and report['replay']['checks_passed'] else 1


if __name__=='__main__':
    raise SystemExit(main())
