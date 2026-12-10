"""复算公开行星关节的零变位名义几何，并与文献速比对照。"""

import argparse
import hashlib
import json
from math import isclose
from pathlib import Path

from gear_contact.io import write_json
from robot_joint import PlanetaryStage, stage_geometry


REFERENCE = next(parent for parent in Path(__file__).resolve().parents
                 if (parent / 'pyproject.toml').is_file()) / 'benchmarks/reference/public_ngw_geometry.json'


def run(output):
    if output.resolve() == REFERENCE.resolve():
        raise ValueError('计算结果路径不能覆盖参照输入')
    reference_bytes = REFERENCE.read_bytes()
    reference = json.loads(reference_bytes)
    cases = []
    for case in reference['cases']:
        # 数据类型要求正齿宽。几何与装配筛查不使用该占位值。
        stage = PlanetaryStage(**case['stage'], face_width_m=case['stage']['module_m'])
        geometry = stage_geometry(stage)
        cases.append({
            **case,
            'computed_ratio': geometry['ratio'],
            'ratio_matches': isclose(geometry['ratio'], case['published_ratio'], rel_tol=0, abs_tol=1e-12),
            'carrier_pitch_circle_diameter_m': 2 * geometry['carrier_radius_m'],
            'assembly_index': geometry['assembly_index'],
            'adjacent_planet_tip_clearance_m': geometry['adjacent_tip_clearance_m'],
            'undercut_screen': geometry['undercut_screen'],
        })
    result = {
        'scope': reference['scope'],
        'reference_sha256': hashlib.sha256(reference_bytes).hexdigest(),
        'cases': cases,
    }
    output.parent.mkdir(parents=True, exist_ok=True)
    write_json(output, result)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True, help='JSON 计算结果路径')
    args = parser.parse_args()
    try:
        result = run(args.output)
    except (ValueError, OSError) as error:
        parser.error(str(error))
    return 0 if all(case['ratio_matches'] for case in result['cases']) else 1


if __name__ == '__main__':
    raise SystemExit(main())
