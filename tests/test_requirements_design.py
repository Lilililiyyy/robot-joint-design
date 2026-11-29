"""独立选型的整数边界、承载淘汰、回代与预算验收。"""
from copy import deepcopy
import hashlib
import json
from pathlib import Path
import tempfile
import unittest

from robot_joint import analyze_joint, design_joint_from_requirements
from robot_joint.requirements_design_cli import export_requirement_design


def small_requirements():
    path = Path(__file__).resolve().parents[1]/'examples/mn8014_design_requirements.json'
    data = json.loads(path.read_text(encoding='utf-8'))
    data['search'].update(ratio_tolerance=0, sun_teeth_range=[25, 25],
                          modules_m=[.0005], face_widths_m=[.012, .020], planet_counts=[3, 4])
    data['analysis']['mesh'].update(phases=12, strips=5)
    return data


class RequirementsDesignTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.data = small_requirements()
        cls.original = deepcopy(cls.data)
        cls.outcome = design_joint_from_requirements(cls.data)

    def test_exact_integer_candidates_and_real_load_selection(self):
        outcome = self.outcome
        self.assertEqual(outcome['candidate_count'], 4)
        self.assertEqual({row['ratio_error'] for row in outcome['candidates']}, {0})
        self.assertEqual([row['status'] for row in outcome['candidates']],
                         ['checks_failed', 'selected', 'geometry_rejected', 'geometry_rejected'])
        self.assertIn('contact_pressure_pa', outcome['candidates'][0]['reasons'])
        self.assertEqual(outcome['status'], 'selected')
        self.assertTrue(outcome['ranking_confirmed'])
        self.assertEqual(outcome['selected']['stage']['face_width_m'], .020)
        self.assertEqual(outcome['selected']['stage']['ring_teeth'], 155)
        self.assertAlmostEqual(outcome['selected']['package']['carrier_pitch_circle_diameter_m'], .045)
        self.assertEqual(self.data, self.original)
        selected = outcome['selected_result']
        self.assertAlmostEqual(selected.inputs['planet_support']['pins']['support_span_m'], .025)
        again = analyze_joint(selected.inputs)
        self.assertEqual(selected.summary, again.summary)
        check = again.cases[0]['sharing']['diagnostics']
        self.assertLess(abs(check['output_torque_balance_n_m']), 1e-9)

    def test_unresolved_budget_and_export_replacement(self):
        limited = deepcopy(self.data)
        limited['maximum_evaluations'] = 1
        incomplete = design_joint_from_requirements(limited)
        self.assertEqual(incomplete['status'], 'inconclusive')
        self.assertEqual(incomplete['candidates'][1]['status'], 'not_evaluated_budget')
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory)/'reports'
            export_requirement_design(self.data, self.outcome, output)
            manifest = json.loads((output/'manifest.json').read_text(encoding='utf-8'))
            for name, digest in manifest['files'].items():
                self.assertEqual(hashlib.sha256((output/name).read_bytes()).hexdigest(), digest)
            self.assertIn('assembly_envelope.json', manifest['files'])
            (output/'notes.txt').write_text('user file', encoding='utf-8')
            export_requirement_design(limited, incomplete, output)
            self.assertFalse((output/'assembly_envelope.json').exists())
            self.assertTrue((output/'notes.txt').exists())
            self.assertIsNone(json.loads((output/'selected_input.json').read_text(encoding='utf-8')))

    def test_required_root_rating_cannot_be_silently_assumed(self):
        strict = deepcopy(self.data)
        strict['required_checks'].append('minimum_bending_safety_factor')
        with self.assertRaisesRegex(ValueError, 'rating_for_stage'):
            design_joint_from_requirements(strict)


if __name__ == '__main__':
    unittest.main()
