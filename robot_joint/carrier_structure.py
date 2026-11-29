"""双板行星架、输出轴和壳体的线弹性梁系。所有尺寸、载荷与刚度使用SI。"""
from __future__ import annotations

from dataclasses import dataclass
from math import pi, sin, cos, tan

import numpy as np
from scipy.linalg import cho_factor, cho_solve

from .planetary import stage_geometry
from .support import _scalar, _array


def _tube(outside, inside):
    area = pi*(outside**2-inside**2)/4
    inertia = pi*(outside**4-inside**4)/64
    return area, inertia, inertia, 2*inertia, .85


def _rectangle(width, depth):
    major, minor = sorted((width, depth), reverse=True)
    ratio = minor/major
    torsion = major*minor**3*(1/3-.21*ratio*(1-ratio**4/12))
    return width*depth, width*depth**3/12, depth*width**3/12, torsion, 5/6


def _beam(start, end, section, young, poisson):
    """两节点三维Timoshenko梁，含轴向、扭转及两平面弯剪。返回全局12×12刚度。"""
    axis = end-start
    span = np.linalg.norm(axis)
    x = axis/span
    reference = np.array([0., 0., 1.]) if abs(x[2]) < .9 else np.array([0., 1., 0.])
    y = np.cross(reference, x)
    y /= np.linalg.norm(y)
    rotation = np.array([x, y, np.cross(x, y)])
    transform = np.kron(np.eye(4), rotation)
    area, iy, iz, torsion, shear_factor = section
    shear = young/(2*(1+poisson))
    local = np.zeros((12, 12))
    pair = np.array([[1., -1.], [-1., 1.]])
    local[np.ix_([0, 6], [0, 6])] = young*area/span*pair
    local[np.ix_([3, 9], [3, 9])] = shear*torsion/span*pair
    for ids, inertia, sign in (([1, 5, 7, 11], iz, 1), ([2, 4, 8, 10], iy, -1)):
        bend = young*inertia
        phi = 12*bend/(shear_factor*shear*area*span**2)
        s = sign*span
        block = np.array([[12, 6*s, -12, 6*s],
                          [6*s, (4+phi)*span**2, -6*s, (2-phi)*span**2],
                          [-12, -6*s, 12, -6*s],
                          [6*s, (2-phi)*span**2, -6*s, (4+phi)*span**2]])
        local[np.ix_(ids, ids)] = bend/((1+phi)*span**3)*block
    return transform.T @ local @ transform


@dataclass
class StructuralLoad:
    """一段任务的附加路径柔度、等效间隙和随行星力变化的有符号齿宽错位。"""
    model: CarrierStructure
    direction: int
    wrench: np.ndarray
    path_compliance_m_per_n: np.ndarray
    path_gap_m: np.ndarray
    base_state: np.ndarray

    def mesh_misalignment(self, forces_n):
        force_maps = self.model.by_direction[self.direction]
        state = self.base_state+force_maps['displacement'] @ forces_n
        return {name: matrix @ state for name, matrix in force_maps['gap_maps'].items()}

    def response(self, forces_n):
        model = self.model
        force_maps = model.by_direction[self.direction]
        state = self.base_state+force_maps['displacement'] @ forces_n
        loads = model.external_basis @ self.wrench[:5]+force_maps['basis'] @ forces_n
        residual = model.stiffness @ state-loads
        spacing = model.layout['pin_span_m']
        planet_axes = (state[model.upper_pins[:, None]+np.arange(2)]
                       - state[model.lower_pins[:, None]+np.arange(2)])/spacing
        ring_axis = state[model.ring+np.array([4, 3])]*[1, -1]
        reactions = -model.bearing_springs*(state[model.shaft_bearings[:, None]+np.arange(3)]
                    - state[model.housing_bearings[:, None]+np.arange(3)])
        return {
            'planet_axis_slope_xy_rad':planet_axes,
            'ring_axis_slope_xy_rad':ring_axis,
            'output_port_displacement_gauge_m_rad':state[model.port:model.port+6],
            'misalignment_m':self.mesh_misalignment(forces_n),
            'external_wrench_path_gap_m':self.path_gap_m,
            'mesh_load_path_deflection_m':self.path_compliance_m_per_n @ forces_n,
            'housing_root_reaction':residual[:6],
            'output_gauge_torque_residual_n_m':float(residual[model.port+5]+self.wrench[5]),
            'free_dof_residual_rel':float(np.linalg.norm(residual[model.active]/model.scale) /
                max(np.linalg.norm(loads[model.active]/model.scale), np.finfo(float).tiny)),
            'bearing_reactions':{
                'reaction_vectors_n':reactions.tolist(),
                'radial_loads_n':np.linalg.norm(reactions[:, :2], axis=1).tolist(),
                'axial_loads_n':np.abs(reactions[:, 2]).tolist(),
                'model':'梁系轴承座相对位移与线性支承弹簧',
                'physical_validation':False},
        }


class CarrierStructure:
    """固定壳体根部，输出绕z自由。通过约束输出Rz选择位移基准，销身由独立销模型处理。"""

    def __init__(self, stage, dimensions, pins):
        geo = stage_geometry(stage)
        n = stage.planet_count
        b = stage.face_width_m
        radius = geo['carrier_radius_m']
        self.lever = 2*radius
        size_names = (
            'plate_thickness_m','gear_end_clearance_m','rim_width_m','spoke_width_m',
            'tie_radius_m','tie_diameter_m','shaft_od_m','shaft_bore_m','motor_length_m',
            'motor_end_clearance_m','bearing_width_m','bearing_od_m','bearing_spacer_m',
            'bearing_shoulder_m','output_flange_m','ring_rim_m','housing_wall_m','motor_od_m')
        materials = ('plate_material','shaft_material','housing_material','tie_material')
        stiffnesses = ('radial_bearing_stiffness_n_per_m','locating_bearing_stiffness_n_per_m')
        if not isinstance(dimensions, dict) or set(dimensions) != set(size_names+materials+stiffnesses):
            raise ValueError('carrier_structure包含未知字段或缺少必要参数')
        sizes = {name:_scalar(dimensions[name], name, positive=True) for name in size_names}
        t, gap = sizes['plate_thickness_m'], sizes['gear_end_clearance_m']
        pin_span = b+2*gap+t
        if not all(abs(item['support_span_m']-pin_span) <= 1e-10
                   for item in ([pins]*n if isinstance(pins, dict) else pins)):
            raise ValueError('销支承跨距须与结构两板中心距一致')
        z_back = pin_span/2+t/2
        z_motor_end = -z_back-sizes['motor_end_clearance_m']
        z_ground = z_motor_end-sizes['motor_length_m']
        bearing_w = sizes['bearing_width_m']
        bearing_spacing = bearing_w+sizes['bearing_spacer_m']
        z_b1 = z_back+sizes['bearing_shoulder_m']+bearing_w/2
        z_b2 = z_b1+bearing_spacing
        z_port = z_b2+bearing_w/2+sizes['output_flange_m']
        ring_root = geo['ring_radius_m']+1.25*stage.module_m
        shell_inner = ring_root+sizes['ring_rim_m']
        shell_outer = shell_inner+sizes['housing_wall_m']
        angles = np.asarray(geo['planet_angles_rad'])
        radial = np.column_stack((np.cos(angles), np.sin(angles), np.zeros(n)))
        tangent = np.column_stack((-np.sin(angles), np.cos(angles), np.zeros(n)))
        tie_angles = angles+pi/n
        ties = sizes['tie_radius_m']*np.column_stack((np.cos(tie_angles), np.sin(tie_angles)))
        centres = geo['planet_centres_xy_m']
        tie_r = sizes['tie_diameter_m']/2
        planet_tip = geo['planet_radius_m']+stage.module_m
        tie_to_gear = float(np.min(np.linalg.norm(ties[:, None, :]-centres[None, :, :], axis=2))) - tie_r-planet_tip
        furthest_node_r = max(radius,sizes['tie_radius_m'])
        rotating_od = 2*max(sizes['tie_radius_m']+tie_r, furthest_node_r+sizes['rim_width_m']/2,
                           np.hypot(furthest_node_r,sizes['spoke_width_m']/2))
        ring_tip = geo['ring_radius_m']-stage.module_m
        motor_clearance = shell_inner-sizes['motor_od_m']/2
        if (sizes['shaft_bore_m'] >= sizes['shaft_od_m'] or sizes['shaft_od_m'] >= sizes['bearing_od_m']
                or tie_to_gear <= 0 or rotating_od/2 >= ring_tip or motor_clearance <= 0):
            raise ValueError('结构名义截面或行星间连接柱与齿轮包络相交')
        self.layout = {'pin_span_m':pin_span, 'carrier_max_od_m':rotating_od,
            'outer_diameter_m':2*shell_outer, 'axial_length_m':z_port-z_ground,
            'bearing_spacing_m':bearing_spacing, 'bearing_load_offset_m':z_port-(z_b1+z_b2)/2,
            'housing_root_z_m':z_ground, 'motor_end_z_m':z_motor_end,
            'plates_centre_z_m':[-pin_span/2, pin_span/2], 'output_z_m':z_port,
            'bearing_centres_z_m':[z_b1,z_b2], 'ring_tip_to_carrier_radius_clearance_m':ring_tip-rotating_od/2,
            'tie_to_planet_tip_clearance_m':tie_to_gear, 'motor_to_housing_radial_clearance_m':motor_clearance,
            'planet_centres_xy_m':centres.tolist(),
            'tie_centres_xy_m':ties.tolist()}
        points = [[0.,0.,z] for z in (z_ground, 0., z_b1, z_b2, pin_span/2, z_b1, z_b2, z_port)]
        for z in (-pin_span/2, pin_span/2):
            for planet, tie in zip(centres, ties):
                points.extend([[*planet,z], [*tie,z]])
        points = np.array(points)
        self.ring, self.port = 6, 42
        self.shaft_bearings = np.array([30,36])
        self.housing_bearings = np.array([12,18])
        lower = np.arange(8,8+2*n)
        upper = lower+2*n
        self.lower_pins, self.upper_pins = 6*lower[::2], 6*upper[::2]
        self.stiffness = np.zeros((len(points)*6,)*2)
        self.elements = []

        def beam(i, j, section, material, role):
            elastic = _scalar(material['youngs_modulus_pa'], '杨氏模量Pa', positive=True)
            nu = _scalar(material['poisson_ratio'], '泊松比')
            if not -1 < nu < .5:
                raise ValueError('各向同性泊松比须在(-1, 0.5)')
            ids = np.r_[6*i:6*i+6, 6*j:6*j+6]
            self.stiffness[np.ix_(ids, ids)] += _beam(points[i], points[j], section, elastic, nu)
            self.elements.append({'from':int(i), 'to':int(j), 'role':role})

        plate = dimensions['plate_material']
        shaft = dimensions['shaft_material']
        for first, second in ((0,1),(1,2),(2,3)):
            beam(first,second,_tube(2*shell_outer,2*shell_inner),dimensions['housing_material'],'housing')
        for first, second in ((4,5),(5,6),(6,7)):
            beam(first,second,_tube(sizes['shaft_od_m'],sizes['shaft_bore_m']),shaft,'output_shaft')
        for ring in (lower,upper):
            for i, j in zip(ring,np.roll(ring,-1)):
                beam(i,j,_rectangle(sizes['rim_width_m'],t),plate,'plate_rim')
        for i in upper:
            beam(4,i,_rectangle(sizes['spoke_width_m'],t),plate,'output_plate_spoke')
        for i, j in zip(lower[1::2],upper[1::2]):
            beam(i,j,_tube(sizes['tie_diameter_m'],0),dimensions['tie_material'],'carrier_tie')
        self.nodes_m = points
        radial_k = _scalar(dimensions['radial_bearing_stiffness_n_per_m'], '输出轴承径向等效刚度', positive=True)
        axial_k = _scalar(dimensions['locating_bearing_stiffness_n_per_m'], '定位轴承轴向等效刚度', positive=True)
        self.bearing_springs = np.array([[radial_k,radial_k,0.],[radial_k,radial_k,axial_k]])
        for shaft_id, shell_id, rates in zip(self.shaft_bearings,self.housing_bearings,self.bearing_springs):
            ids = np.r_[shaft_id:shaft_id+3,shell_id:shell_id+3]
            spring = np.diag(rates)
            self.stiffness[np.ix_(ids,ids)] += np.block([[spring,-spring],[-spring,spring]])
        self.active = np.delete(np.arange(6,self.stiffness.shape[0]),self.port+5-6)
        free = self.stiffness[np.ix_(self.active,self.active)]
        self.scale = np.sqrt(np.diag(free))
        self.factor = cho_factor(free/np.outer(self.scale,self.scale))
        self.external_basis = np.zeros((len(points)*6,5))
        self.external_basis[self.port:self.port+5] = np.eye(5)
        self.external_displacement = self._solve(self.external_basis)
        alpha = stage.pressure_angle_rad
        self.by_direction = {}
        for sign in (1,-1):
            basis = np.zeros((len(points)*6,n))
            sp = np.zeros((n,len(points)*6))
            pr = np.zeros_like(sp)
            for j, (lo,hi) in enumerate(zip(self.lower_pins,self.upper_pins)):
                for seat in (lo,hi):
                    basis[seat:seat+3,j] = sign*tangent[j]
                ring_force = -sign*tangent[j]+tan(alpha)*radial[j]
                basis[self.ring:self.ring+3,j] = ring_force
                basis[self.ring+3:self.ring+6,j] = np.cross(geo['ring_radius_m']*radial[j],ring_force)
                sun_normal = sign*cos(alpha)*tangent[j]+sin(alpha)*radial[j]
                ring_normal = sign*cos(alpha)*tangent[j]-sin(alpha)*radial[j]
                for matrix, normal in ((sp,sun_normal),(pr,ring_normal)):
                    matrix[j,hi:hi+2] = b*normal[:2]/pin_span
                    matrix[j,lo:lo+2] = -b*normal[:2]/pin_span
                pr[j,self.ring+3:self.ring+5] = b*np.array([ring_normal[1],-ring_normal[0]])
            displacement = self._solve(basis)
            compliance = basis.T @ displacement
            self.by_direction[sign] = {'basis':basis, 'displacement':displacement,
                'compliance':(compliance+compliance.T)/2, 'gap_maps':{'sun_planet':sp,'planet_ring':pr}}
        pure_torque = np.full(n,1/(n*self.lever))
        self.equal_share_torsional_stiffness_n_m_per_rad = 1/float(
            pure_torque @ self.by_direction[1]['compliance'] @ pure_torque)

    def _solve(self, loads):
        displacement = np.zeros_like(loads)
        displacement[self.active,:] = cho_solve(self.factor,
            loads[self.active,:]/self.scale[:,None])/self.scale[:,None]
        return displacement

    def for_wrench(self, wrench):
        """输出扭矩+号沿原NGW约定，五分量侧向/轴向/倾覆载荷施加在输出端口。"""
        values = _array(wrench, '输出端载荷', (6,))
        sign = 1 if values[5] >= 0 else -1
        force_maps = self.by_direction[sign]
        baseline = self.external_displacement @ values[:5]
        return StructuralLoad(self,sign,values,force_maps['compliance'],
                              force_maps['basis'].T @ baseline,baseline)
