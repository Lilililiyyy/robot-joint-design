"""梁单元解析解、结构路径虚功与回填集成验证。"""
from copy import deepcopy
import math
import unittest

import numpy as np

from examples.mn8014_structure_comparison import DESIGN, ROOT, _config, _read
from robot_joint import analyze_joint
from robot_joint.carrier_structure import _beam, _tube
from robot_joint.support import two_bearing_reactions


class CarrierStructureTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        base = _read(DESIGN/'selected_input.json')
        cls.config, cls.structure = _config(base,_read(ROOT/'examples/mn8014_structure.json'),20,8,5)
        cls.result = analyze_joint(cls.config)

    def test_single_cantilever_matches_closed_form(self):
        length, young, poisson = .082, 70e9, .3
        section = _tube(.016,.008)
        area, iy, iz, torsion, shear_factor = section
        shear = young/(2*(1+poisson))
        k = _beam(np.zeros(3), np.array([length,0.,0.]), section, young, poisson)
        required = np.array([
            length/(young*area),
            length**3/(3*young*iz)+length/(shear_factor*shear*area),
            length**3/(3*young*iy)+length/(shear_factor*shear*area),
            length/(shear*torsion),length/(young*iy),length/(young*iz)])
        compliance = np.linalg.inv(k[6:,6:])
        np.testing.assert_allclose(np.diag(compliance), required, rtol=2e-14)
        self.assertAlmostEqual(compliance[5,1]/(length**2/(2*young*iz)),1,places=12)
        self.assertAlmostEqual(compliance[4,2]/(-length**2/(2*young*iy)),1,places=12)

    def test_reciprocity_and_equal_share_under_pure_torque(self):
        geometry = self.structure
        for sign in (1,-1):
            feedback = geometry.for_wrench([0,0,0,0,0,18*sign])
            c = feedback.path_compliance_m_per_n
            np.testing.assert_allclose(c,c.T,atol=1e-19)
            self.assertGreater(np.linalg.eigvalsh(c)[0],0)
            f = np.full(3,18/(3*geometry.lever))
            response = feedback.response(f)
            delta = c @ f
            np.testing.assert_allclose(delta,np.full(3,delta.mean()),atol=1e-13)
            self.assertAlmostEqual(geometry.lever*18/delta.mean()/
                geometry.equal_share_torsional_stiffness_n_m_per_rad,1,places=10)
            np.testing.assert_allclose(response['bearing_reactions']['reaction_vectors_n'],0,atol=1e-8)
            self.assertLess(abs(response['output_gauge_torque_residual_n_m']),1e-9)

    def test_signed_normal_projection_for_both_working_flanks(self):
        model = self.structure
        stage = self.config['stage']
        alpha, width = stage['pressure_angle_rad'], stage['face_width_m']
        planet_axis = np.array([.001,.002])
        ring_axis = np.array([.0015,-.0007])
        state = np.zeros(model.stiffness.shape[0])
        upper = model.upper_pins[0]
        state[upper:upper+2] = planet_axis*model.layout['pin_span_m']
        state[model.ring+3:model.ring+5] = [-ring_axis[1],ring_axis[0]]
        for sign in (1,-1):
            maps = model.by_direction[sign]['gap_maps']
            sun = width*np.dot([math.sin(alpha),sign*math.cos(alpha)],planet_axis)
            ring = width*np.dot([-math.sin(alpha),sign*math.cos(alpha)],planet_axis-ring_axis)
            self.assertAlmostEqual((maps['sun_planet'] @ state)[0],sun,places=14)
            self.assertAlmostEqual((maps['planet_ring'] @ state)[0],ring,places=14)

    def test_real_contacts_receive_final_misalignment_and_bearing_reactions_balance(self):
        for segment, case in zip(self.config['duty_segments'],self.result.cases):
            wrench = np.array(segment['output_wrench'],dtype=float)
            sharing = case['sharing']
            feedback = self.structure.for_wrench(wrench)
            expected = feedback.mesh_misalignment(sharing['tangential_forces_n'])
            for mesh, contacts in case['contacts'].items():
                adopted = [contact.inputs['misalignment_m'] for contact in contacts]
                np.testing.assert_allclose(adopted,expected[mesh],atol=1e-14)
                self.assertGreater(max(abs(expected[mesh])),1e-6)
            pin_force = np.r_[np.sum(sharing['carrier_pin_forces_xy_n'],axis=0),0.]
            equivalent = wrench.copy()
            equivalent[:3] += pin_force
            equivalent[3:] += np.cross([0,0,-self.structure.layout['output_z_m']],pin_force)
            statics = two_bearing_reactions(equivalent, self.config['bearings']['spacing_m'],
                                            self.config['bearings']['load_offset_m'])
            np.testing.assert_allclose(case['bearing_reactions']['reaction_vectors_n'],
                                         statics['reaction_vectors_n'],atol=1e-8)
            self.assertTrue(sharing['coupling']['converged'])
            self.assertLess(abs(sharing['diagnostics']['output_torque_balance_n_m']),1e-9)
            self.assertLess(case['support']['free_dof_residual_rel'],1e-10)
            self.assertTrue(math.isclose(case['precision']['output_torsional_stiffness_n_m_per_rad'],
                     sharing['output_torsional_stiffness_n_m_per_rad'],rel_tol=1e-13))

    def test_incompatible_support_or_pin_span_is_rejected(self):
        config = deepcopy(self.config)
        config['support'] = {}
        with self.assertRaisesRegex(ValueError,'不能与显式支承'):
            analyze_joint(config)
        config.pop('support')
        config['planet_support']['pins']['support_span_m'] += .001
        with self.assertRaisesRegex(ValueError,'两板中心距'):
            analyze_joint(config)
