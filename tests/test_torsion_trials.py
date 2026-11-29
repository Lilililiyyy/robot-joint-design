"""验收锁止端映射、四分支、源信号复用和多试次误差判定。"""
import csv
import json
import math
from pathlib import Path
import tempfile
import unittest

from robot_joint import describe_torsion_trial, normalize_torsion_trial, verify_torsion_trials
from robot_joint.torsion_trial_cli import run_torsion_trial_study


ROOT = next(p for p in Path(__file__).resolve().parents if (p/'pyproject.toml').is_file())
TEMPLATE = ROOT/'examples/torsion_trial_template'
WINDOW = [2, 8]


def fixture(role):
    study = json.loads((TEMPLATE/'study.json').read_text(encoding='utf-8'))
    entry = next(item for item in study['trials'] if item['role']==role)
    with (TEMPLATE/entry['csv']).open(encoding='utf-8', newline='') as stream:
        rows = [{key: value if key=='phase' else float(value) for key, value in row.items()}
                for row in csv.DictReader(stream)]
    return rows, entry['metadata']


def normalize(rows, meta):
    return normalize_torsion_trial(rows, meta, zero_torque_band_n_m=.05)


class TorsionTrialTests(unittest.TestCase):
    def test_output_encoder_polarity_and_measured_lock_angle(self):
        rows, meta = fixture('fit')
        row = rows[0]
        row.update(input_encoder_rad=7.2*.007, output_encoder_rad=-.003, torque_n_m=-2)
        result = normalize(rows, {**meta, 'torque_polarity':-1, 'encoder_polarity':{'input':1,'output':-1}})
        sample = result['samples'][0]
        self.assertEqual(sample['output_torque_n_m'], 2)
        self.assertAlmostEqual(sample['relative_angle_rad'], .004)
        self.assertAlmostEqual(sample['fixture_corrected_angle_rad'], .00396)
        output_only = [{'time_s':0., 'torque_n_m':2., 'output_encoder_rad':.004, 'phase':'loading'}]
        result = normalize(output_only, {**meta,'locked_port':'input','encoder_polarity':{'output':-1}})
        self.assertAlmostEqual(result['samples'][0]['relative_angle_rad'], .004)

    def test_command_ramp_phase_and_same_torque_separation_without_fixture(self):
        rows, meta = fixture('fit')
        new_rows = [{'time_s':row['time_s'],'torque_n_m':row['torque_n_m'],
                     'input_encoder_rad':row['input_encoder_rad']} for row in rows]
        reported = {**meta, 'torque_source':'command', 'encoder_polarity':{'input':1},
                    'fixture_compliance_rad_per_n_m':None, 'fixture_calibration_ref':None}
        trial = normalize(new_rows, reported)
        self.assertEqual(trial['samples'][3]['phase'], 'loading')
        self.assertEqual(trial['samples'][4]['phase'], 'hold')
        self.assertEqual(trial['samples'][5]['phase'], 'unloading')
        self.assertEqual(trial['samples'][8]['phase'], 'transition')
        self.assertIsNone(trial['samples'][1]['fixture_corrected_angle_rad'])
        audit = describe_torsion_trial(trial, absolute_torque_window_n_m=WINDOW)
        self.assertEqual(audit['angle_field'],'relative_angle_rad')
        self.assertAlmostEqual(audit['phase_fits']['positive']['loading']['stiffness_n_m_per_rad'], 1/.00102)
        self.assertEqual(audit['evidence'],'one_trial_description')
        self.assertGreater(audit['same_torque_separation']['positive']['matched_torques'],0)
        with self.assertRaisesRegex(ValueError,'实测反力'):
            verify_torsion_trials([trial],[normalize(new_rows[:-1],{**reported,'trial_id':'not_fit'})],
                absolute_torque_window_n_m=WINDOW, verification_limit_rad=1e-4)

    def test_trial_identity_and_setup_are_checked(self):
        rows, meta = fixture('fit')
        fit = normalize(rows, meta)
        copy = normalize([{**row,'time_s':row['time_s']+100} for row in rows],
                         {**meta,'trial_id':'renamed','source_ref':'copied'})
        held_rows, held_meta = fixture('verification')
        with self.assertRaisesRegex(ValueError,'原始信号'):
            verify_torsion_trials([fit],[copy],absolute_torque_window_n_m=WINDOW,verification_limit_rad=1e-5)
        changed = normalize(held_rows,{**held_meta,'angle_reference_id':'different_zero'})
        with self.assertRaisesRegex(ValueError,'角度基准'):
            verify_torsion_trials([fit],[changed],absolute_torque_window_n_m=WINDOW,verification_limit_rad=1e-5)
        unlabeled = [{key:value for key,value in row.items() if key!='phase'} for row in held_rows]
        with self.assertRaisesRegex(ValueError,'标注'):
            normalize(unlabeled,held_meta)
        with self.assertRaisesRegex(ValueError,'严格递增'):
            normalize(list(reversed(held_rows)),held_meta)

    def test_cli_verification_and_failure_preserve_scope(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            summary = run_torsion_trial_study(TEMPLATE/'study.json',root/'pass')
            verification = summary['verification']
            self.assertEqual(verification['evidence'],'synthetic_replay')
            self.assertTrue(verification['within_limit'])
            self.assertEqual(verification['verification_trial_ids'],['verification_01'])
            for phase, expected in (('loading',1000),('unloading',2000)):
                result = verification['by_phase'][phase]
                for branch in result['branches'].values():
                    self.assertTrue(math.isclose(branch['stiffness_n_m_per_rad'],expected,rel_tol=1e-12))
                self.assertAlmostEqual(result['verification']['maximum_absolute_error_rad'],3e-6)
            manifest = json.loads((root/'pass/manifest.json').read_text(encoding='utf-8'))
            self.assertIn('fit_and_verification.csv',manifest['files'])
            study = json.loads((TEMPLATE/'study.json').read_text(encoding='utf-8'))
            study['verification_limit_rad'] = 2e-6
            config = root/'strict.json'
            config.write_text(json.dumps(study),encoding='utf-8')
            strict = run_torsion_trial_study(config,root/'fail',source_dir=TEMPLATE)
            self.assertFalse(strict['verification']['within_limit'])
            self.assertTrue((root/'fail/fit_and_verification.csv').is_file())
