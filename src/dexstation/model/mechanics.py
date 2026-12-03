"""Mechanical parameters and derived read interfaces. No hardware or simulator imports."""
from copy import deepcopy
from functools import cache
import json
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET

import numpy as np

from dexstation.contracts.validation import _validate
from dexstation.model.physics import physics_manifest, simulation_mechanics

_DEFAULT = Path(__file__).parents[1] / 'examples/ar5_g20/data/workbench.json'
_SCHEMA = Path(__file__).parents[1] / 'contracts/schemas/workbench.schema.json'
STIFFNESS_SOURCE = 'original workstation jointImpedance stiffness'
DAMPING_SOURCE = 'derived: fixed-home diagonal critical damping estimate, not a manufacturer value'


def load_legacy_drive_set():
    """Read the simulation defaults used without a station motion profile."""
    return json.loads((_DEFAULT.parent.parent / 'motion_assets/legacy.json').read_text())


@cache
def _mechanics_schema():
    return json.loads(_SCHEMA.read_text())['properties']['mechanics']


@cache
def _default_parameters():
    return json.loads(_DEFAULT.read_text())['mechanics']


def validate_mechanics(value):
    """Schema checks plus cross-field checks that JSON Schema cannot express."""
    _validate(value, _mechanics_schema())
    margin = value['soft_limit_margin_deg']
    for bounds in value['controller_soft_limits'].values():
        if any(lo + margin >= hi - margin for lo, hi in zip(bounds['lower_deg'], bounds['upper_deg'])):
            raise ValueError('mechanics: soft-limit margin leaves an empty command interval')
    return value


def mechanical_parameters(spec):
    """Return a detached snapshot; legacy WorkcellSpec uses the packaged workbench."""
    value = getattr(spec, 'mechanics', None)
    if value is None:
        value = _default_parameters()
    return deepcopy(validate_mechanics(value))


def _source(spec):
    return getattr(spec, 'mechanics_source', None) or str(_DEFAULT) + '#/mechanics'


def _side(side):
    if side not in ('left', 'right'):
        raise ValueError('side must be left or right')


def command_limits(spec, side):
    """Seven command bounds, in arm joint order, in degrees and radians, with provenance."""
    _side(side)
    p = mechanical_parameters(spec)
    bounds = p['controller_soft_limits'][side]
    low = np.asarray(bounds['lower_deg']) + p['soft_limit_margin_deg']
    high = np.asarray(bounds['upper_deg']) - p['soft_limit_margin_deg']
    return dict(lower_deg=low.tolist(), upper_deg=high.tolist(),
                lower_rad=np.radians(low).tolist(), upper_rad=np.radians(high).tolist(),
                controller_soft_limits=deepcopy(bounds), margin_deg=p['soft_limit_margin_deg'],
                source=_source(spec), derivation='controller soft limits inset by soft_limit_margin_deg')


def hand_mass(spec, side):
    """Total hand subtree mass; the shared scalar applies to each side."""
    _side(side)
    return dict(mass_kg=mechanical_parameters(spec)['hand_mass_kg'], source=_source(spec))


def arm_stiffness(spec, side):
    _side(side)
    return dict(values=mechanical_parameters(spec)['drive']['stiffness_nm_per_rad'],
                units='Nm/rad', source=STIFFNESS_SOURCE, parameter_source=_source(spec))


def scale_hand_inertials(root, total_mass):
    """Uniformly scale every hand mass and inertia tensor, preserving inertial origins."""
    inertials = root.findall('link/inertial')
    original = sum(float(i.find('mass').get('value')) for i in inertials)
    if not np.isfinite(original) or original <= 0:
        raise ValueError('hand subtree must have positive finite total mass')
    factor = total_mass / original
    for inertial in inertials:
        mass = inertial.find('mass')
        mass.set('value', str(float(mass.get('value')) * factor))
        for key, value in inertial.find('inertia').attrib.items():
            inertial.find('inertia').set(key, str(float(value) * factor))
    return factor


def initial_joint_positions(spec, side):
    """Composed arm.home_q and hand.home_q, including task initial hand state."""
    from dexstation.examples.ar5_g20.mapping import G20_JOINT_NAMES
    _side(side)
    arm, hand = getattr(spec, side + '_arm'), getattr(spec, side + '_hand')
    prefix = 'right_' if side == 'right' else ''
    return dict(zip(arm.joint_names, arm.home_q)) | dict(zip([prefix+n for n in G20_JOINT_NAMES], hand.home_q))


def urdf_mass_matrix(root, positions):
    """Full fixed-base rigid-body M(q) from link CoM Jacobians and URDF inertia.

    M = sum(m Jv.T Jv + Jw.T R I_com R.T Jw). All movable joints
    remain independent: the diagonal represents other joints locked.
    Armature is deliberately excluded and added once by arm_drive().
    """
    from dexstation.model.kinematics import _origin
    joints = root.findall('joint')
    active = [j.get('name') for j in joints if j.get('type') != 'fixed']
    indices = {n: i for i, n in enumerate(active)}
    by_name = {j.get('name'): j for j in joints}
    child_joints = {j.find('child').get('link'): j for j in joints}
    links = {link.get('name'): link for link in root.findall('link')}
    poses, ancestry, axes, origins = {}, {}, {}, {}

    def visit(name):
        if name in poses:
            return
        if name not in child_joints:
            poses[name], ancestry[name] = np.eye(4), []
            return
        joint = child_joints[name]
        parent = joint.find('parent').get('link')
        visit(parent)
        pose = poses[parent] @ _origin(joint)
        ancestors = ancestry[parent].copy()
        kind = joint.get('type')
        if kind != 'fixed':
            n = joint.get('name')
            axis_element = joint.find('axis')
            axis = np.array([float(v) for v in ('1 0 0' if axis_element is None else axis_element.get('xyz')).split()])
            axis /= np.linalg.norm(axis)
            axes[n], origins[n] = pose[:3, :3] @ axis, pose[:3, 3].copy()
            ancestors.append(n)
            q = positions[n]
            if kind in ('revolute', 'continuous'):
                cross = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
                pose[:3, :3] = pose[:3, :3] @ (np.eye(3) + np.sin(q)*cross + (1-np.cos(q))*(cross@cross))
            elif kind == 'prismatic':
                pose[:3, 3] += pose[:3, :3] @ (axis*q)
            else:
                raise ValueError('unsupported mass-matrix joint: '+kind)
        poses[name], ancestry[name] = pose, ancestors

    matrix = np.zeros((len(active), len(active)))
    for name, link in links.items():
        visit(name)
        inertial = link.find('inertial')
        if inertial is None:
            continue
        pose = poses[name] @ _origin(inertial)
        a = {k: float(v) for k, v in inertial.find('inertia').attrib.items()}
        tensor = np.array([[a['ixx'],a['ixy'],a['ixz']], [a['ixy'],a['iyy'],a['iyz']], [a['ixz'],a['iyz'],a['izz']]])
        inertia = pose[:3,:3] @ tensor @ pose[:3,:3].T
        linear, angular = np.zeros((3,len(active))), np.zeros((3,len(active)))
        for n in ancestry[name]:
            if by_name[n].get('type') == 'prismatic':
                linear[:,indices[n]] = axes[n]
            else:
                linear[:,indices[n]] = np.cross(axes[n], pose[:3,3]-origins[n])
                angular[:,indices[n]] = axes[n]
        matrix += float(inertial.find('mass').get('value')) * linear.T @ linear + angular.T @ inertia @ angular
    return matrix, active


def arm_drive(spec, side, *, armature=None):
    """K and derived D at the composed initial pose, after proportional hand scaling."""
    from dexstation.model.robot_description import compose_robot_urdf
    _side(side)
    if armature is None:
        armature = json.loads((_DEFAULT.parent.parent / 'motion_assets/station.json').read_text())['arm']['armature_kg_m2']
    armature = np.broadcast_to(np.asarray(armature,float),(7,)).copy()
    if not np.isfinite(armature).all() or np.any(armature < 0):
        raise ValueError('armature must be finite and nonnegative')
    with tempfile.TemporaryDirectory(prefix='mechanics-') as directory:
        path = compose_robot_urdf(spec, Path(directory)/'robot.urdf', side)
        matrix, names = urdf_mass_matrix(ET.parse(path).getroot(), initial_joint_positions(spec, side))
    diagonal = np.array([matrix[names.index(n),names.index(n)] for n in getattr(spec,side+'_arm').joint_names])
    stiffness = arm_stiffness(spec, side)
    damping = 2*np.sqrt(np.asarray(stiffness['values'])*(diagonal+armature))
    return dict(stiffness=stiffness, damping=dict(values=damping.tolist(), units='Nm*s/rad', source=DAMPING_SOURCE),
                armature_kg_m2=armature.tolist(), mass_matrix_diagonal_kg_m2=diagonal.tolist(),
                q_home=initial_joint_positions(spec, side), parameter_source=_source(spec))


def mechanics_snapshot(spec):
    """HTTP-friendly snapshot. Missing local model assets are explicitly unavailable."""
    arms = {}
    for side in ('left', 'right'):
        try:
            drive = arm_drive(spec, side)
        except FileNotFoundError:
            drive = dict(stiffness=arm_stiffness(spec, side), damping=dict(values=None, units='Nm*s/rad',
                         source=DAMPING_SOURCE, unavailable='model assets are not installed'))
        arms[side] = dict(command_limits=command_limits(spec, side), drive=drive)
    return dict(arms=arms, hands={s: hand_mass(spec,s) for s in arms}, source=_source(spec))
