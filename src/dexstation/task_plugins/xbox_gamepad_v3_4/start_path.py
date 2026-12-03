"""Build and check the discrete real-QTE targets from measured arms to home."""

from copy import copy
from dataclasses import asdict, dataclass
from functools import cached_property
import math
import xml.etree.ElementTree as ET

import numpy as np

from dexstation.control.replay_admission import assess_replay_arm_goals
from dexstation.control.workspace_limits import Obstacle, RobotGeometry
from dexstation.model.kinematics import rpy_to_matrix
from dexstation.model.mechanics import command_limits
from dexstation.model.spec import pose_to_matrix
from dexstation.runtime.controller import load_control_limits, require_control_limits

from .autopilot_source import APPROACH_STEP_DEG
from .free_autopilot.constants import ARC_SNAP_EPSILON

GAMEPAD_MODEL = 'Asset CoACD convex decomposition, with up to about 2.4 mm enclosure excess'


@dataclass(frozen=True)
class PathBlock:
    target_index: int
    side: str
    link: str
    obstacle: str
    distance_m: float | None
    check: str
    distance_reason: str | None = None


@dataclass(frozen=True)
class StartPath:
    kind: str
    length_deg: float
    arcs_deg: tuple
    targets: tuple
    block: PathBlock | None = None

    def to_record(self):
        check = 'blocked' if self.block else 'clear' if self.targets else 'no_targets'
        return dict(kind=self.kind, length_deg=self.length_deg, target_count=len(self.targets),
                    check=check, block=asdict(self.block) if self.block else None,
                    gamepad_model=GAMEPAD_MODEL, settle_residual_deg=None,
                    settle_residual_reason='Measured arm settle has not been established')


def _move_triangles(triangles, pose):
    return triangles @ pose[:3, :3].T + pose[:3, 3]


def _urdf_origin(element):
    pose = np.eye(4)
    origin = element.find('origin')
    if origin is not None:
        pose[:3, 3] = [float(x) for x in origin.get('xyz', '0 0 0').split()]
        pose[:3, :3] = rpy_to_matrix([float(x) for x in origin.get('rpy', '0 0 0').split()])
    return pose


def _obj_pieces(path):
    # Match the CoACD object/group boundaries used by autopilot_clearance.PadBody.
    vertices, faces, groups = [], [], []
    for line in path.read_text(encoding='utf-8').splitlines():
        words = line.split()
        if not words:
            continue
        kind = words[0]
        if kind in ('o', 'g'):
            if faces:
                groups.append(faces)
                faces = []
        elif kind == 'v':
            vertices.append([float(value) for value in words[1:4]])
        elif kind == 'f':
            faces.append([int(index.split('/')[0]) - 1 for index in words[1:]])
    if faces:
        groups.append(faces)
    vertices = np.asarray(vertices)
    return [vertices[np.asarray(group)] for group in groups]


def gamepad_obstacles(gamepad):
    from xbox_gamepad_physics.resources import resource_path

    urdf = resource_path('robotwin', gamepad.profile, 'mobility.urdf', prepare=False)
    root = ET.parse(urdf).getroot()
    joints = {joint.find('child').get('link'): joint for joint in root.findall('joint')}
    transforms = {'controller_body': pose_to_matrix(gamepad.root_pose)}

    def rest_pose(link):
        if link not in transforms:
            joint = joints[link]
            transforms[link] = rest_pose(joint.find('parent').get('link')) @ _urdf_origin(joint)
        return transforms[link]

    obstacles = []
    for link in root.findall('link'):
        name = link.get('name')
        for collision in link.findall('collision'):
            mesh = collision.find('geometry/mesh')
            if mesh is None:
                continue
            pose = rest_pose(name) @ _urdf_origin(collision)
            scale = np.array([float(x) for x in mesh.get('scale', '1 1 1').split()])
            path = urdf.parent / mesh.get('filename')
            for ordinal, triangles in enumerate(_obj_pieces(path)):
                obstacle = f'gamepad:{path.stem}#{ordinal}'
                obstacles.append(Obstacle.convex(obstacle, _move_triangles(triangles * scale, pose)))
    return obstacles


def _fixture_obstacles(spec):
    obstacles = [Obstacle.box('table', spec.table.pose, spec.table.half_extents)]
    for fixture in spec.fixtures:
        # Composed FixtureSpec.collision carries the task's robots flag.
        if not fixture.collision:
            continue
        if fixture.type == 'box':
            obstacles.append(Obstacle.box(fixture.name, fixture.pose, fixture.half_extents))
        else:
            import trimesh

            model = trimesh.load(fixture.mesh, force='mesh')
            model.merge_vertices()
            pose = pose_to_matrix(fixture.pose)
            for i, component in enumerate(model.split(only_watertight=False)):
                if len(component.faces) >= 4:
                    obstacles.append(Obstacle.convex(
                        f'{fixture.name}#{i}', _move_triangles(component.triangles, pose),
                    ))
    return obstacles


class StartPathPlanner:
    def __init__(self, scene, sides):
        self.scene, self.sides = scene, tuple(sides)

    @cached_property
    def limits(self):
        limits, status = load_control_limits(self.scene)
        require_control_limits(status)
        return limits

    @cached_property
    def mechanical_bounds(self):
        return {side: command_limits(self.scene.spec, side) for side in self.sides}

    @cached_property
    def geometry(self):
        spec = self.scene.spec
        return {side: RobotGeometry(spec, side, check_hand=True) for side in self.sides}

    @cached_property
    def obstacles(self):
        spec = self.scene.spec
        return _fixture_obstacles(spec) + gamepad_obstacles(spec.gamepad)

    def _platform_limits(self, arms):
        limits = self.limits
        if not hasattr(limits, 'robots') or all(arms[side] is not None for side in limits.robots):
            return limits
        # The station profile checks independent arms. Scope out an unmeasured
        # idle side without manufacturing a pose for it.
        if limits.robot_pairs:
            return None
        scoped = copy(limits)
        scoped.robots = {side: robot for side, robot in limits.robots.items() if arms[side] is not None}
        scoped.clear_temporal_cache()
        return scoped

    def _platform_block(self, index, side, target, arms, hands, limits):
        if limits is None:
            return PathBlock(index, side, 'other_arm', 'measurement', None, 'platform',
                             'Paired-arm limits require both measured arms')
        goals = dict(arms, **{side: target})
        mechanical = {side: self.mechanical_bounds[side]}
        report, accepted = assess_replay_arm_goals(limits, mechanical, goals, hands)
        if accepted[side]:
            return None
        for violation in report.spatial:
            if violation.side == side:
                return PathBlock(index, side, violation.link, violation.obstacle,
                                 violation.distance_m, 'platform')
        for violation in report.angular:
            if violation.side == side:
                return PathBlock(index, side, violation.joint, 'facing', None, 'platform',
                                 'Facing constraint has no linear distance')
        bounds = mechanical[side]
        bad = np.flatnonzero((target < bounds['lower_rad']) | (target > bounds['upper_rad']))
        link = f'J{bad[0] + 1}' if len(bad) else 'arm'
        return PathBlock(index, side, link, 'mechanical_bounds', None, 'platform',
                         'Joint bound has no linear distance')

    def _geometry_block(self, index, side, target, hand):
        surfaces, _ = self.geometry[side].world(target, hand)
        for link, (_, points) in surfaces.items():
            for obstacle in self.obstacles:
                near = np.all((points >= obstacle.lo) & (points <= obstacle.hi), axis=1)
                if near.any():
                    distance = obstacle.distance(points[near])
                    if distance < 0:
                        return PathBlock(index, side, link, obstacle.name, distance, 'planner')
        return None

    def plan(self, arms, hands):
        spec = self.scene.spec
        if any(arms[side] is None or hands[side] is None for side in self.sides):
            raise ValueError('Start path requires measured moving arms and hands')
        measured = {side: np.asarray(arms[side], float) for side in self.sides}
        homes = {side: np.asarray(getattr(spec, side + '_arm').home_q, float) for side in self.sides}
        deltas = {side: homes[side] - measured[side] for side in self.sides}
        length = max((float(np.degrees(np.abs(delta).max())) for delta in deltas.values()), default=0.)
        if length == 0:
            return StartPath('zero_length', 0., (), ())

        count = math.ceil(length / APPROACH_STEP_DEG - ARC_SNAP_EPSILON)
        arcs = (0., *(length - k * APPROACH_STEP_DEG for k in range(count - 1, 0, -1)), length)
        moving = tuple(side for side in self.sides if np.any(deltas[side]))
        targets = tuple({side: measured[side] + (arc / length) * deltas[side] for side in moving}
                        for arc in arcs[:-1]) + ({side: homes[side] for side in moving},)
        limits = self._platform_limits(arms)
        for index, target in enumerate(targets):
            for side, goal in target.items():
                block = self._platform_block(index, side, goal, arms, hands, limits)
                if block is None:
                    block = self._geometry_block(index, side, goal, hands[side])
                if block is not None:
                    return StartPath('joint_line', length, arcs, targets, block)
        return StartPath('joint_line', length, arcs, targets)
