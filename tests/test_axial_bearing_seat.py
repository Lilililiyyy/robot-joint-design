"""轴向闭合角点、端盖凝聚和回填后支承静力平衡。"""
from itertools import product
from copy import deepcopy
from pathlib import Path
import tempfile
import unittest

import numpy as np

from examples.mn8014_assembly_review import BASE, ROOT, _config, _read, axial_review, run
from robot_joint import analyze_joint
from robot_joint.axial_stack import AxialStack
from robot_joint.io import _write
from robot_joint.support import two_bearing_reactions


class AxialStackAndSeatTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.drawing = _read(ROOT/'examples/mn8014_assembly.json')
        cls.axial = axial_review(cls.drawing)
        nominal = {key:row['nominal_mm'] for key,row in cls.drawing['dimensions'].items()}
        prior = _read(BASE/'input_20mm.json')
        prior['mesh'].update(phases=8,strips=5)
        cls.config,cls.frame = _config(prior,cls.drawing,cls.axial,nominal,'small_seat')

    def test_interval_matches_independent_exhaustive_enumeration(self):
        sizes = {
            'a': {'nominal_mm':2.,'limits_mm':[1.9,2.1],'thermal_group':'hot','expansion_per_k':1e-4},
            'b': {'nominal_mm':1.,'limits_mm':[.8,1.1],'thermal_group':'hot','expansion_per_k':2e-4},
            'c': {'nominal_mm':3.,'limits_mm':[2.75,3.25]}}
        stack = AxialStack(sizes,{'hot':[0.,25.]})
        observed = stack.evaluate({'a':1,'b':-2,'c':.5})
        expected = [a*(1+1e-4*t)-2*b*(1+2e-4*t)+.5*c
                    for a,b,c,t in product([1.9,2.1],[.8,1.1],[2.75,3.25],[0.,25.])]
        self.assertAlmostEqual(min(expected),observed['min']['value_mm'])
        self.assertAlmostEqual(max(expected),observed['max']['value_mm'])

    def test_previous_internal_interference_and_revised_envelope(self):
        review = self.axial
        self.assertLess(review['previous_layout']['motor_to_carrier_minimum_mm'],0)
        self.assertAlmostEqual(review['nominal_stations_mm']['output_face'],72.25)
        self.assertAlmostEqual(review['worst_envelope_mm'],72.5492933)
        self.assertTrue(review['all_passed'])
        for name in ('cover_to_carrier','ring_full_face','floating_engagement'):
            # 同一端盖基准在相对闭合式中必须抵消。
            self.assertNotIn('case_joint',review['clearances'][name]['controlling']['terms'])

    def test_failed_stack_replaces_previous_coupled_status(self):
        drawing = deepcopy(self.drawing)
        drawing['axial_limit_mm'] = 72
        with tempfile.TemporaryDirectory() as folder:
            out = Path(folder)
            input_path = out/'entry.json'
            report_path = out/'coupled_results.json'
            _write(input_path,drawing)
            _write(report_path,{'status':'completed','scenarios':[{'checks_passed':True}]})
            with self.assertRaisesRegex(ValueError,'尺寸链未闭合'):
                run(out,input_path)
            self.assertFalse(_read(out/'axial_stack.json')['all_passed'])
            self.assertEqual(_read(report_path),{'status':'not_evaluated','scenarios':[]})

    def test_seat_reciprocity_and_bearing_force_recovery(self):
        c = self.frame.bearing_seat_compliance
        np.testing.assert_allclose(c,c.T,atol=1e-20)
        self.assertGreater(np.linalg.eigvalsh(c)[0],0)
        self.assertGreater(abs(c[0,2]),1e-9)
        wrench = [22.,-13.,4.,.16,-.37,0.]
        response = self.frame.for_wrench(wrench).response(np.zeros(3))['bearing_reactions']
        expected = two_bearing_reactions(wrench,self.config['bearings']['spacing_m'],
                                         self.config['bearings']['load_offset_m'],axial_share=0.)
        np.testing.assert_allclose(response['reaction_vectors_n'],expected['reaction_vectors_n'],atol=1e-8)
        reactions = np.ravel(response['reaction_vectors_n'])[[0,1,3,4,5]]
        np.testing.assert_allclose(response['seat_displacement_from_rigid_cover_m'],-c @ reactions,atol=1e-17)

    def test_seat_reaches_gear_and_output_bearing_checks(self):
        joint = analyze_joint(self.config)
        for case in joint.cases:
            support = case['support']
            self.assertTrue(case['sharing']['coupling']['converged'])
            self.assertLess(abs(support['output_gauge_torque_residual_n_m']),1e-9)
            self.assertGreater(max(abs(x) for x in case['bearing_reactions']['seat_displacement_from_rigid_cover_m']),0)
            for name,contacts in case['contacts'].items():
                np.testing.assert_allclose([c.inputs['misalignment_m'] for c in contacts],
                                           support['misalignment_m'][name])
