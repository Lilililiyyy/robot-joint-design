"""MN8014实装尺寸验收的区间规则、复算门禁和原工况回填。"""
from copy import deepcopy
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from examples.mn8014_assembly_review import BASE, ROOT, _read
from examples.mn8014_as_built import inspect_measurement, run
from robot_joint.io import _write


DRAWING_PATH = ROOT/'examples/mn8014_assembly.json'
FIXTURE_DIR = ROOT/'examples/mn8014_as_built'


class Mn8014AsBuiltTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.drawing = _read(DRAWING_PATH)
        cls.fixtures = {name:_read(FIXTURE_DIR/(name+'.json'))
                        for name in ('pass','interference','remeasure')}

    def test_synthetic_cases_cover_all_three_decisions(self):
        for data in self.fixtures.values():
            self.assertEqual(data['data_kind'],'synthetic')
            self.assertIn('合成',data['source_ref'])
        accepted, interference, uncertain = (
            inspect_measurement(self.fixtures[name],self.drawing)
            for name in ('pass','interference','remeasure'))
        self.assertEqual([accepted['status'],interference['status'],uncertain['status']],
                         ['pass','fail','remeasure'])

        for report in (accepted,interference,uncertain):
            self.assertEqual(report['overall_length']['status'],'pass')
        self.assertAlmostEqual(accepted['overall_length']['maximum_mm'],72.303)
        self.assertAlmostEqual(accepted['checks']['cover_to_carrier']['minimum_mm'],.653)
        clash = interference['checks']['motor_to_carrier']
        self.assertEqual(clash['status'],'fail')
        self.assertAlmostEqual(clash['maximum_mm'],-.194)
        borderline = uncertain['dimension_checks']['case_joint']
        self.assertEqual(borderline['status'],'remeasure')
        self.assertAlmostEqual(borderline['minimum_mm'],61.323)
        self.assertAlmostEqual(borderline['maximum_mm'],61.335)

    def test_shared_datum_uncertainty_cancels_in_relative_clearance(self):
        data = deepcopy(self.fixtures['pass'])
        data['dimensions']['case_joint']['uncertainty_mm'] = .03
        before = inspect_measurement(self.fixtures['pass'],self.drawing)['checks']['cover_to_carrier']
        after = inspect_measurement(data,self.drawing)['checks']['cover_to_carrier']
        self.assertEqual(after['minimum_mm'],before['minimum_mm'])
        self.assertEqual(after['maximum_mm'],before['maximum_mm'])

    def test_missing_measurement_is_not_nominal_or_a_pass(self):
        data = deepcopy(self.fixtures['pass'])
        data['dimensions'].pop('motor_projection')
        result = inspect_measurement(data,self.drawing)
        self.assertEqual(result['status'],'remeasure')
        self.assertIn('motor_projection',result['missing_dimensions'])
        self.assertEqual(result['checks']['motor_to_carrier']['status'],'remeasure')
        self.assertIsNone(result['checks']['motor_to_carrier']['minimum_mm'])
        self.assertEqual(result['overall_length']['status'],'pass')

    def test_rejects_unknown_dimensions_and_untraceable_temperature(self):
        data = deepcopy(self.fixtures['pass'])
        data['dimensions']['case_join'] = data['dimensions']['case_joint']
        with self.assertRaises(ValueError):
            inspect_measurement(data,self.drawing)
        warm = deepcopy(self.fixtures['pass'])
        warm['measurement_temperature_c'] = 22
        with self.assertRaises(ValueError):
            inspect_measurement(warm,self.drawing)
        warm['temperature_correction_ref'] = '合成样件温度修正记录，输入尺寸已换算至20 °C'
        self.assertEqual(inspect_measurement(warm,self.drawing)['status'],'pass')

    def test_nonpassing_inspection_clears_previous_replay_without_solving(self):
        with tempfile.TemporaryDirectory() as folder:
            out = Path(folder)
            report_path = out/'report.json'
            with patch('examples.mn8014_as_built.analyze_joint') as solver:
                for name in ('interference','remeasure'):
                    _write(report_path,{'replay':{'status':'completed','joint_input':{'old':True}}})
                    report = run(FIXTURE_DIR/(name+'.json'),DRAWING_PATH,out)
                    self.assertEqual(report['replay']['status'],'skipped')
                    self.assertFalse(_read(report_path)['replay'].get('joint_input'))
                solver.assert_not_called()

    def test_accepted_fixture_reuses_all_four_loads_and_as_built_dimensions(self):
        with tempfile.TemporaryDirectory() as folder:
            out = Path(folder)
            report = run(FIXTURE_DIR/'pass.json',DRAWING_PATH,out)
            replay = report['replay']
            self.assertEqual(replay['status'],'completed')
            self.assertTrue(replay['checks_passed'])
            case = replay['joint_input']
            baseline = _read(BASE/'input_20mm.json')
            self.assertEqual(case['duty_segments'],baseline['duty_segments'])
            self.assertEqual([row['label'] for row in replay['duties']],
                             [row['label'] for row in baseline['duty_segments']])
            self.assertAlmostEqual(case['stage']['face_width_m'],.019974)
            self.assertEqual(case['carrier_structure']['bearing_width_m'],[.003982,.003967])
            self.assertEqual(_read(out/'report.json')['replay']['status'],'completed')
