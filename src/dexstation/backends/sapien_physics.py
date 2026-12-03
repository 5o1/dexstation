"""Dual-arm collection adapter, with an explicitly renderer-free CPU path.

Only drive targets are changed during replay. Initial qpos assignment is shared
by reset and measured-pose initialization.
"""
from __future__ import annotations

from dexstation.contracts.versions import GAMEPAD_CHANNEL_KIND, SAPIEN_SNAPSHOT_VERSION
import math
from fractions import Fraction
from numbers import Real
import copy
import os
from pathlib import Path
import tempfile
import time
import xml.etree.ElementTree as ET

import numpy as np

from dexstation.control.commands import ArmCommand, HandCommand
from dexstation.backends.clock import advance_requested_time, exact_time
from dexstation.backends.gamepad_signals import asset_declarations
from dexstation.backends.object_types import object_type
from dexstation.backends.channel_types import channel_type
from dexstation.model.hand_collision import hand_collision_path
from dexstation.model.mechanics import arm_drive, load_legacy_drive_set
from dexstation.recording.episode import FINGERS, SIDES, Observation, fingertip_offsets
from dexstation.examples.ar5_g20.mapping import G20_JOINT_NAMES, apply_mimic_joint_positions
from dexstation.examples.ar5_g20.model import SAPIEN_HAND_MIMIC
from dexstation.model.robot_description import compose_robot_urdf
from dexstation.model.fixture_collision import add_sapien_fixture_collision, configure_sapien_shapes, configure_category_shapes, sapien_shapes
from dexstation.profiles.urdf_import import DeclaredUrdfLoader, apply_joint_model
from dexstation.profiles.sapien_scene import create_sapien_cpu_scene, validate_gamepad_scene
from dexstation.model.physics import validate_fixed_interfaces
from dexstation.contracts.profiles import RuntimeScene
from dexstation.contracts.backend import RobotObservation, StepObservation
from dexstation.contracts.measured_state import MeasuredPose, MeasurementError
from dexstation.profiles.task_objects import load_task_object, collision_options, render_spec

PHYSICS_DT = 0.001
PHYSICS_DT_EXACT = Fraction(1, 1000)
_LEGACY_DRIVES = load_legacy_drive_set()
HAND_GAINS = _LEGACY_DRIVES['hand']
ARM_GAINS = _LEGACY_DRIVES['arm']


def _physics_urdf(source, destination):
    """Strip rendering input before SAPIEN parses it; preserve all physics."""
    source, destination = Path(source), Path(destination)
    root = ET.parse(source).getroot()
    for parent in root.iter():
        for child in list(parent):
            if child.tag in {"visual", "material"}:
                parent.remove(child)
    for mesh in root.iter("mesh"):
        name = mesh.get("filename", "")
        if name and not name.startswith(("/", "package://")):
            mesh.set("filename", str((source.parent / name).resolve()))
    ET.ElementTree(root).write(destination, encoding="unicode")
    return destination


def _load_robot_urdf(loader, urdf, hand_urdf, side):
    if hand_urdf is None or not hand_collision_path(hand_urdf).is_file():
        return loader.load(str(urdf))

    # The per-loader multiple-mesh flag would also split the arm STL hulls.
    # Keep the composed builder's arm records and parse the declared hand separately.
    [robot], _, _ = loader.parse(str(urdf))
    hand_path = _physics_urdf(hand_urdf, urdf.with_name(urdf.stem + '_hand.urdf'))
    loader.load_multiple_collisions_from_file = True
    try:
        [hand], _, _ = loader.parse(str(hand_path))
    finally:
        loader.load_multiple_collisions_from_file = False
    prefix = 'right_' if side == 'right' else ''
    hand_records = {prefix + link.name: link.collision_records for link in hand.link_builders}
    for link in robot.link_builders:
        if link.name in hand_records and link.collision_records:
            link.collision_records = hand_records[link.name]
    return robot.build()


class _PhysicsLoader:
    """Public-loader adapter for asset URDFs that still contain visual tags."""
    def __init__(self, loader, directory, records=None):
        object.__setattr__(self, "_loader", DeclaredUrdfLoader(loader, records))
        object.__setattr__(self, "_directory", directory)

    def __getattr__(self, name):
        return getattr(self._loader, name)

    def __setattr__(self, name, value):
        setattr(self._loader, name, value)

    def _path(self, path):
        return str(_physics_urdf(path, self._directory / "gamepad_physics.urdf"))

    def parse(self, path, *args, **kwargs):
        return self._loader.parse(self._path(path), *args, **kwargs)

    def load(self, path, *args, **kwargs):
        return self._loader.load(self._path(path), *args, **kwargs)

    def load_multiple(self, path, *args, **kwargs):
        return self._loader.load_multiple(self._path(path), *args, **kwargs)


class _PhysicsScene:
    def __init__(self, scene, directory, records=None):
        self._scene, self._directory, self._records = scene, directory, records

    def __getattr__(self, name):
        return getattr(self._scene, name)

    def create_urdf_loader(self):
        return _PhysicsLoader(self._scene.create_urdf_loader(), self._directory, self._records)


def _solver_record(gamepad, robots):
    """xbox-gamepad-physics >= 0.4.3 selects the gamepad's solver iterations from
    the scene timestep at load time. PhysX solves an island (and a merged batch)
    with the maximum iterations of its members, so the robots' counts matter too."""
    policy = getattr(gamepad, "solver_policy", None)
    record = dict(policy=None if policy is None else dict(
        timestep_s=policy.timestep_s, validated_timestep_s=policy.validated_timestep_s,
        iterations=None if policy.iterations is None else list(policy.iterations), source=policy.source))
    def readback(articulation):
        try:
            return [articulation.get_solver_position_iterations(), articulation.get_solver_velocity_iterations()]
        except AttributeError:
            return None
    record["gamepad_readback"] = readback(getattr(gamepad, "articulation", None))
    record["robot_readback"] = {side: readback(robot) for side, robot in robots.items()}
    return record


def _pose(sapien, values):
    return sapien.Pose(list(values[:3]), list(values[3:]))


def _world_pose(link):
    pose = link.get_entity_pose()
    values = np.asarray([*pose.p, *pose.q], dtype=float)
    values[3:] /= np.linalg.norm(values[3:])
    if values[3] < 0:
        values[3:] *= -1
    return values


def _fingertip_poses(distal_poses, offsets):
    """Translate the native distal-link poses to the recorded fingertip origins."""
    # The scalar tip_pose path normalizes the quaternion again for its rotation
    # matrix while keeping the orientation from _world_pose in the returned pose.
    if not np.isfinite(distal_poses).all():
        raise ValueError("pose must contain only finite numbers")
    quaternions = distal_poses[:, 3:]
    norms = np.array([np.linalg.norm(quaternion) for quaternion in quaternions])
    if np.any(norms == 0):
        raise ValueError("pose quaternion must be non-zero")
    w, x, y, z = (quaternions / norms[:, None]).T
    rotation = np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]).transpose(2, 0, 1).copy()
    distal_poses[:, :3] += (rotation @ offsets[:, :, None])[:, :, 0]
    return distal_poses


def _part_joints(spec, side):
    prefix = "right_" if side == "right" else ""
    return {
        side + "_arm": getattr(spec, side + "_arm").joint_names,
        side + "_hand": tuple(prefix + name for name in G20_JOINT_NAMES),
    }


def _set_robot_pose(robot, joints, q, v, targets):
    robot.set_qpos(q)
    robot.set_qvel(v)
    for name, value in targets.items():
        joints[name].set_drive_target(float(value))


def _observe_object_pose(backend, obj, channel, raw):
    return obj.pose()


def _observe_object_velocity(backend, obj, channel, raw):
    return obj.velocity()


def _observe_articulation_q(backend, obj, channel, raw):
    return obj.body.get_qpos().tolist()


def _observe_contact(backend, obj, channel, raw):
    targets = {getattr(link, 'entity', link) for link in obj.links()}
    value = []
    for group in raw[channel.name]['with']:
        side, kind = group.split('_', 1)
        entities = {link.entity for name, link in backend.links[side].items()
            if name.startswith('AR5_') == (kind == 'arm')}
        value.append(any(any(b.entity in entities for b in contact.bodies)
            and any(b.entity in targets for b in contact.bodies)
            and any(p.separation <= 0 for p in contact.points)
            for contact in backend.scene.get_contacts()))
    return value


class CollectionSapienBackend:
    """CPU PhysX collection backend; rendering is an explicit separate option."""
    name = "sapien"
    mimic = SAPIEN_HAND_MIMIC
    timestep_s = PHYSICS_DT
    timestep_source = "workbench 1 kHz"

    def __init__(self, spec, work_dir=None, render=False, resource_root=None,
                 environment_collisions=True, gamepad_collisions=None, motion_profile=None):
        if render:
            raise ValueError("collection physics is renderer-free; use OperatorView")
        import sapien

        self.runtime_scene = spec if isinstance(spec, RuntimeScene) else None
        if self.runtime_scene is not None:
            recorded_mode = self.runtime_scene.identity.get('workbench', {}).get('mimic')
            if recorded_mode is not None and recorded_mode != self.mimic:
                raise ValueError(f'Physics replay requires hand mimic mode {recorded_mode!r}; this SAPIEN backend uses {self.mimic!r}')
        self.object_definitions = self.runtime_scene.objects if self.runtime_scene else ()
        if self.runtime_scene is not None:
            spec = render_spec(self.runtime_scene)
        self.spec = spec
        validate_fixed_interfaces(spec)
        self._joint_models = {}
        self.objects = {}
        if spec.right_arm is None or spec.right_hand is None:
            raise ValueError("collection requires both arms and both hands")
        self.motion = None
        if motion_profile is not None and motion_profile != 'legacy':
            from dexstation.control.joint_motion import JointMotion, limits_from_spec
            self.motion = JointMotion(spec, motion_profile, limits=limits_from_spec(spec))
        self.drive_set = self.motion.profile['name'] if self.motion is not None else _LEGACY_DRIVES['name']
        self.environment_collisions = bool(environment_collisions)
        # gamepad-contact: robots touch only the gamepad, so a hanging master arm
        # passes through the table instead of jamming against it.
        self.gamepad_collisions = self.environment_collisions if gamepad_collisions is None else bool(gamepad_collisions)
        self.work_dir = Path(work_dir or tempfile.mkdtemp(prefix="collection_sapien_"))
        self.work_dir.mkdir(parents=True, exist_ok=True)
        self.render_enabled = bool(render)
        self.scene, self.native_cpu_workers = create_sapien_cpu_scene(sapien, getattr(spec, 'sapien_scene', None))
        self.scene.set_timestep(PHYSICS_DT)
        self.tip_offsets = fingertip_offsets(spec)
        self._observation_tip_offsets = np.asarray(
            [self.tip_offsets[side][finger] for side in SIDES for finger in FINGERS],
            dtype=float,
        )
        self._fixed_actors = []
        table = self.scene.create_actor_builder()
        if self.environment_collisions:
            table.add_box_collision(half_size=list(spec.table.half_extents))
        actor = table.build_static(name="table")
        actor.set_pose(_pose(sapien, spec.table.pose))
        configure_sapien_shapes(actor)
        self._fixed_actors.append(actor)
        # compose() also projects static task objects into spec.fixtures for the
        # legacy WorkcellSpec view; those are built once below by load_task_object.
        static_objects = {obj.name for obj in self.object_definitions if object_type(obj.type).static}
        for fixture in spec.fixtures:
            if not fixture.collision or fixture.name in static_objects:
                continue
            if fixture.parent not in (None, spec.world_frame):
                raise ValueError("collection collision fixture must be world-fixed")
            builder = self.scene.create_actor_builder()
            if self.environment_collisions:
                add_sapien_fixture_collision(builder, fixture)
            actor = builder.build_static(name=fixture.name)
            actor.set_pose(_pose(sapien, fixture.pose))
            configure_sapien_shapes(actor, exclude_fixture_gamepad=True)
            self._fixed_actors.append(actor)
        if self.runtime_scene is not None:
            for actor in self._fixed_actors:
                configure_category_shapes(actor, 'environment')
            for obj in self.object_definitions:
                if object_type(obj.type).static:
                    self.objects[obj.name] = load_task_object(self.scene, obj, work_dir=self.work_dir, collisions=self.environment_collisions)
        self.robots, self.joints, self.links, self.joint_order = {}, {}, {}, {}
        self._robot_entities = set()
        self._observation_joints = {}
        self._observation_links = []
        self.motion_drives = {}
        for index, side in enumerate(SIDES):
            arm, hand = getattr(spec, side + "_arm"), getattr(spec, side + "_hand")
            urdf = compose_robot_urdf(spec, self.work_dir / (side + "_robot.urdf"), side)
            urdf = _physics_urdf(urdf, self.work_dir / (side + "_physics.urdf"))
            loader = DeclaredUrdfLoader(self.scene.create_urdf_loader(), self._joint_models)
            loader.fix_root_link = True
            loader.native_mimic_joints = True
            robot = _load_robot_urdf(loader, urdf, hand.urdf, side)
            robot.set_root_pose(_pose(sapien, arm.base_pose))
            self.robots[side] = robot
            self.joints[side] = {j.name: j for j in robot.get_active_joints()}
            self.joint_order[side] = list(self.joints[side])
            self.links[side] = {link.name: link for link in robot.get_links()}
            prefix = "right_" if side == "right" else ""
            indices = {name: i for i, name in enumerate(self.joint_order[side])}
            self._observation_joints[side] = (
                [indices[prefix + name] for name in G20_JOINT_NAMES],
                [indices[name] for name in arm.joint_names],
            )
            links = self.links[side]
            self._observation_links.append((
                links[prefix + hand.root_link],
                tuple(links[prefix + finger + "_distal"] for finger in FINGERS),
            ))
            drive = arm_drive(spec, side, armature=ARM_GAINS['armature'])
            for i, name in enumerate(arm.joint_names):
                self._configure(self.joints[side][name], dict(ARM_GAINS,
                    stiffness=drive['stiffness']['values'][i], damping=drive['damping']['values'][i]))
            for name in G20_JOINT_NAMES:
                self._configure(self.joints[side][prefix + name], HAND_GAINS)
            if self.motion is not None:
                values = self.motion.drive_parameters(side,backend='sapien')
                for kind, names in (('arm', arm.joint_names), ('hand', [prefix+n for n in G20_JOINT_NAMES])):
                    for i, name in enumerate(names):
                        joint=self.joints[side][name]
                        joint.set_drive_property(stiffness=float(values[kind]['stiffness'][i]), damping=float(values[kind]['damping'][i]),
                            force_limit=float(np.finfo(np.float32).max) if values[kind]['force_limit'] is None else float(values[kind]['force_limit'][i]), mode='force')
                        joint.set_armature([float(values[kind]['armature'][i])]);joint.friction=0.
                self.motion_drives[side]={kind:{k:None if v is None else v.tolist() for k,v in settings.items()} for kind,settings in values.items()}
            # Configuration cannot recreate a motor on an authored follower.
            apply_joint_model(robot, self._joint_models[id(robot)])
            for name in arm.joint_names:
                self._joint_models[id(robot)][name]['drive_sources'] = {
                    'stiffness': dict(source=drive['stiffness']['source'], status='sourced'),
                    'damping': dict(source=drive['damping']['source'], status='estimate')}
            for name in (prefix+n for n in G20_JOINT_NAMES):
                profile_source = (f"motion profile {self.motion.profile['name']} hand" if self.motion is not None
                                  else 'motion_assets/legacy.json hand')
                self._joint_models[id(robot)][name]['drive_sources'] = {
                    key: dict(source=profile_source+'; physical parameter unidentified', status='unknown')
                    for key in ('stiffness','damping','force_limit','armature')}
            if self.motion is not None:
                hand_names = [prefix+n for n in G20_JOINT_NAMES]
                for key in ('stiffness', 'damping', 'force_limit'):
                    self.motion_drives[side]['hand'][key] = [float(getattr(self.joints[side][n], key)) for n in hand_names]
            for link in robot.get_links():
                if self.motion is not None:
                    # Vendor baseline specifies joint PD, not extra world-space body drag.
                    link.linear_damping = 0.
                    link.angular_damping = 0.
                configure_sapien_shapes(link)
                if self.runtime_scene is not None:
                    configure_category_shapes(link, 'robot')
                self._robot_entities.add(link.entity)
                for shape in link.get_collision_shapes():
                    groups = list(shape.get_collision_groups())
                    groups[2] |= 0x00010000 << index
                    shape.set_collision_groups(groups)
        self.teleop_hand_bounds = {s: np.array([self.joints[s][('right_' if s=='right' else '')+n].get_limits()[0]
                                  for n in G20_JOINT_NAMES]).T.tolist() for s in SIDES}
        self._target_writers = {}
        for side in SIDES:
            prefix = 'right_' if side == 'right' else ''
            for kind, names in (('arm', getattr(spec, side+'_arm').joint_names),
                                ('hand', (prefix+n for n in G20_JOINT_NAMES))):
                self._target_writers[side+'_'+kind] = tuple(
                    self.joints[side][name].set_drive_target for name in names)
        if self.motion is not None:self._reset_robot_pose()
        previous_resources = os.environ.get("XBOX_GAMEPAD_PHYSICS_RESOURCES")
        if resource_root is not None:
            os.environ["XBOX_GAMEPAD_PHYSICS_RESOURCES"] = str(resource_root)
        self.gamepad = None
        try:
            if self.runtime_scene is None:
                from xbox_gamepad_physics.robotwin import load_into_scene
                self.gamepad = load_into_scene(
                    _PhysicsScene(self.scene, self.work_dir, self._joint_models),
                    _pose(sapien, spec.gamepad.root_pose), fixed_root=spec.gamepad.fixed_root,
                    profile=spec.gamepad.profile, attach_visual=False,
                    collision=spec.gamepad.collision)
                validate_gamepad_scene(self.scene, self.gamepad)
                from dexstation.profiles.physics_materials import capture_asset_materials
                self._standalone_materials = capture_asset_materials(self.gamepad)
            else:
                for obj in self.object_definitions:
                    if not object_type(obj.type).static:
                        self.objects[obj.name] = load_task_object(self.scene, obj,
                            physics_scene=_PhysicsScene(self.scene, self.work_dir, self._joint_models), work_dir=self.work_dir)
                self.gamepad = next((o.gamepad for o in self.objects.values() if o.gamepad is not None), None)
                for obj in self.objects.values():
                    for link in obj.links():
                        configure_sapien_shapes(link, preserve_contact_offsets=getattr(obj, 'asset_materials', None) is not None)
                        configure_category_shapes(link, 'object', collision_options(obj.definition))
        finally:
            if resource_root is not None:
                if previous_resources is None:
                    os.environ.pop("XBOX_GAMEPAD_PHYSICS_RESOURCES", None)
                else:
                    os.environ["XBOX_GAMEPAD_PHYSICS_RESOURCES"] = previous_resources
        self.gamepad_solver = _solver_record(self.gamepad, self.robots)
        self.gamepad_signals = {}
        if self.runtime_scene is not None:
            for channel in self.runtime_scene.channels:
                if channel.kind == GAMEPAD_CHANNEL_KIND:
                    self.gamepad_signals[channel.name] = asset_declarations(self.objects[channel.object].gamepad)
        elif self.gamepad is not None:
            self.gamepad_signals['gamepad'] = asset_declarations(self.gamepad)
        self.solver_record = dict(robots=self.gamepad_solver['robot_readback'], objects={})
        for name, obj in self.objects.items():
            self.solver_record['objects'][name] = _solver_record(obj.gamepad,
                {'body': obj.articulation or obj.rigid_body()})
        if self.gamepad is not None:
            if self.runtime_scene is None:
                for link in self.gamepad.articulation.get_links():
                    configure_sapien_shapes(link, exclude_fixture_gamepad=True, preserve_contact_offsets=True)
            self._initial_gamepad_q = dict(self.gamepad.joint_positions())
            if not self.gamepad_collisions:
                for link in self.gamepad.articulation.get_links():
                    for shape in link.get_collision_shapes():
                        groups = list(shape.get_collision_groups())
                        groups[0] = groups[1] = 0
                        shape.set_collision_groups(groups)
        self._configure_declared_physics()
        self.reset()

    def _configure_declared_physics(self):
        from dexstation.profiles.physics_materials import configure_native_scene
        extra = [self.gamepad.articulation] if self.runtime_scene is None and self.gamepad is not None else []
        extra_materials = [(self.gamepad.asset_id, self.gamepad.articulation.get_links(),
            self._standalone_materials, self.gamepad)] if extra else []
        self.material_record, self.rigid_attachment_record = configure_native_scene(
            self.scene, self.spec, self.robots, self.objects, self._fixed_actors, extra, extra_materials)

    def physics_readback(self):
        from dexstation.backends.physics_readback import native_physics_readback
        return native_physics_readback(self)

    @staticmethod
    def _configure(joint, gains):
        joint.set_drive_property(stiffness=gains["stiffness"], damping=gains["damping"],
                                 force_limit=gains["force_limit"], mode="force")
        joint.set_armature([gains["armature"]])

    def required_parts(self) -> tuple[str, ...]:
        return tuple(part for side in self.robots for part in _part_joints(self.spec, side))

    def _reset_robot_pose(self):
        for side in SIDES:
            targets = {
                name: value
                for part, names in _part_joints(self.spec, side).items()
                for name, value in zip(names, getattr(self.spec, part).home_q)
            }
            q = np.asarray([targets[n] for n in self.joint_order[side]])
            _set_robot_pose(self.robots[side], self.joints[side], q, np.zeros_like(q), targets)

    def initialize_rollout(self, start_pose):
        self.motion.reset(self.initialize_joint_pose(start_pose, source='rollout'))

    def initialize_joint_pose(self, start_pose, *, source='hand_init'):
        from dexstation.contracts.measured_state import PartMeasurement
        parts, seed = [], {}
        for side in SIDES:
            for part, names in _part_joints(self.spec, side).items():
                values = tuple(start_pose.get(part, getattr(self.spec, part).home_q))
                seed[part] = values
                parts.append(PartMeasurement(part, tuple(names), values, ('derived',) * len(names),
                                             0, 0, 'certified_seed' if source == 'rollout' else 'simulated_seed', {}, source))
        self.initialize(MeasuredPose(tuple(parts), source))
        return seed

    def initialize(self, pose: MeasuredPose) -> None:
        """Install the measured state at the articulation's scalar precision."""
        required = self.required_parts()
        measurements = {}
        for measurement in pose.parts:
            part = measurement.part
            if part not in required:
                raise MeasurementError(part, 'part: unexpected measurement')
            if part in measurements:
                raise MeasurementError(part, 'part: duplicate measurement')
            measurements[part] = measurement
        for part in required:
            if part not in measurements:
                raise MeasurementError(part, 'part: missing measurement')

        previous, seeds, references = {}, {}, {}
        for side, robot in self.robots.items():
            q = robot.get_qpos().copy()
            order = self.joint_order[side]
            targets, owners = {}, {}
            for part, names in _part_joints(self.spec, side).items():
                measurement = measurements[part]
                if len(measurement.joints) != len(set(measurement.joints)):
                    raise MeasurementError(part, 'joints: duplicate joint name')
                if len(measurement.joints) != len(measurement.q):
                    raise MeasurementError(part, 'q: length differs from joints')
                if len(measurement.joints) != len(measurement.provenance):
                    raise MeasurementError(part, 'provenance: length differs from joints')
                if not measurement.stationary:
                    raise MeasurementError(part, 'stationary: missing evidence')
                values = dict(zip(measurement.joints, measurement.q))
                for name, provenance in zip(measurement.joints, measurement.provenance):
                    if name not in names:
                        raise MeasurementError(part, f'joints.{name}: unexpected joint')
                    if provenance not in ('measured', 'derived'):
                        raise MeasurementError(part, f'provenance.{name}: expected measured or derived')
                for name in names:
                    if name not in values:
                        raise MeasurementError(part, f'q.{name}: missing joint')
                    value = values[name]
                    if isinstance(value, (bool, np.bool_)) or not isinstance(value, Real) or not math.isfinite(value):
                        raise MeasurementError(part, f'q.{name}: expected a finite radian value')
                    with np.errstate(over='ignore'):
                        targets[name] = q.dtype.type(value)
                    if not math.isfinite(targets[name]):
                        raise MeasurementError(part, f'q.{name}: radian value exceeds articulation precision')
                    owners[name] = part
                references[part] = [float(targets[name]) for name in names]
            previous[side] = (q, robot.get_qvel().copy(), {
                name: self._drive_target(side, name) for name in order
            })
            seeds[side] = (np.asarray([targets[name] for name in order]), targets, owners)

        motion_state = self.motion.snapshot() if self.motion is not None else None
        updated = []
        try:
            for side, (q, targets, owners) in seeds.items():
                updated.append(side)
                robot = self.robots[side]
                _set_robot_pose(robot, self.joints[side], q, np.zeros_like(q), targets)
                actual = robot.get_qpos()
                velocity = robot.get_qvel()
                for index, name in enumerate(self.joint_order[side]):
                    part = owners[name]
                    drive = self._drive_target(side, name)
                    if actual[index] != q[index]:
                        raise MeasurementError(part, f'q.{name}: articulation readback differs from seed')
                    if drive != targets[name]:
                        raise MeasurementError(part, f'drive_target.{name}: readback differs from seed')
                    if velocity[index] != 0:
                        raise MeasurementError(part, f'qvel.{name}: stationary velocity readback is nonzero')
            if self.motion is not None:
                self.motion.reset(references)
        except Exception:
            for side in updated:
                _set_robot_pose(self.robots[side], self.joints[side], *previous[side])
            if self.motion is not None:
                self.motion.restore(motion_state)
            raise
        self.applied_reference = references

    def _drive_target(self, side, name):
        return float(np.asarray(self.joints[side][name].get_drive_target()).item())

    def reset(self):
        self._ticks = 0
        self._requested_time = Fraction(0)
        self._robot_contact = False
        self._reset_robot_pose()
        # Compatible with the installed asset release that predates ResetRequest.
        # This is initialization/reset, never a substitute for contact dynamics.
        if getattr(self, 'runtime_scene', None) is not None:
            for obj in self.objects.values():
                obj.restore(obj.initial)
        elif self.gamepad is not None:
            self.gamepad.set_joint_positions(self._initial_gamepad_q)
            self.gamepad.articulation.set_qvel(np.zeros(len(self._initial_gamepad_q)))
        self.applied_reference = {}
        if self.motion is not None:self.motion.reset()

    def apply(self, commands):
        if self.motion is not None:
            self.motion.accept(commands)
            return
        self._apply_targets(commands)

    def _apply_targets(self, commands):
        for command in commands:
            if command.side not in SIDES:
                raise ValueError("command side must be left or right")
            side = command.side
            if isinstance(command, HandCommand):
                values = apply_mimic_joint_positions(side, [command.joint_positions[n] for n in G20_JOINT_NAMES],
                                                     hand_model=getattr(self.spec, "hand_model", None))
                key = side+'_hand'
            elif isinstance(command, ArmCommand):
                values = np.asarray(command.positions, float)
                if values.shape != (7,):
                    raise ValueError("arm command requires seven radians")
                key = side+'_arm'
            else:
                raise TypeError("unsupported collection command")
            self._write_drive_targets(key, values)

    def _apply_motion_targets(self):
        for key, values in self.motion.drive_references():
            if key.endswith('_hand'):
                values = apply_mimic_joint_positions(key.split('_')[0], values,
                                                    hand_model=getattr(self.spec, "hand_model", None))
            self._write_drive_targets(key, values)

    def _write_drive_targets(self, key, values):
        values = np.asarray(values, dtype=float)
        if not np.isfinite(values).all():
            raise ValueError("drive targets must be finite")
        targets = values.tolist()
        for write, target in zip(self._target_writers[key], targets):
            write(target)
        self.applied_reference[key] = targets

    def step(self, dt):
        self._requested_time = advance_requested_time(self._requested_time, dt)
        target_tick = self._requested_time // PHYSICS_DT_EXACT
        self._robot_contact = False
        while self._ticks < target_tick:
            before_step = getattr(self, 'before_step', None)
            if before_step is not None:before_step(self._ticks*PHYSICS_DT)
            if self.motion is not None:
                self.motion.advance_to(self._ticks*PHYSICS_DT, return_commands=False)
                self._apply_motion_targets()
            after_input = getattr(self, 'after_input', None)
            if after_input is not None:after_input()
            for robot in self.robots.values():
                robot.set_qf(robot.compute_passive_force(gravity=True, coriolis_and_centrifugal=True))
            self.scene.step()
            self._ticks += 1
            self._robot_contact = self._robot_contact or self._has_robot_contact()
        if any(not np.isfinite(robot.get_qpos()).all() for robot in self.robots.values()):
            raise FloatingPointError("nonfinite SAPIEN articulation state")

    def contact_force(self, side, robot_link, obj, obj_link=None):
        """World force (N) that one robot link exerts on one gamepad link during the last physics step.

        Read-only sensing for input sources (the IK autopilot's stick force loop); nothing is recorded.
        """
        prefix = 'right_' if side == 'right' else ''
        robot = self.links[side][prefix + robot_link].entity
        if self.runtime_scene is None:
            targets = {next(link.entity for link in self.gamepad.articulation.get_links() if link.name == obj)}
        else:
            targets = {getattr(link, 'entity', link) for link in self.objects[obj].links()
                       if obj_link is None or link.name == obj_link}
        total = np.zeros(3)
        for contact in self.scene.get_contacts():
            entities = [body.entity for body in contact.bodies]
            if robot in entities and any(target in entities for target in targets):
                # New contract observes force ON the robot. Legacy autopilot asks
                # for force exerted BY it; preserve that independent old entry.
                sign = 1. if entities[0] is robot else -1.
                if self.runtime_scene is None:
                    sign = -sign
                for point in contact.points:
                    total += sign * np.asarray(point.impulse, float) / PHYSICS_DT
        return total

    def _has_robot_contact(self):
        # PhysX reports contact-offset candidates before surfaces meet. Match
        # MuJoCo's geometric dist <= 0 convention, not merely point presence.
        for contact in self.scene.get_contacts():
            robot_pair = None
            for point in contact.points:
                distance = float(point.separation)
                if robot_pair is None:
                    robot_pair = any(body.entity in self._robot_entities for body in contact.bodies)
                if not math.isfinite(distance):
                    raise ValueError("contact distance must be finite")
                if robot_pair and distance <= 0.:
                    return True
        return False

    def observe(self):
        hands, arms = [], []
        for side in SIDES:
            q = self.robots[side].get_qpos()
            hand_joints, arm_joints = self._observation_joints[side]
            hands.append(q[hand_joints])
            arms.append(q[arm_joints])
        palms = np.asarray([_world_pose(palm) for palm, _ in self._observation_links])
        distals = np.asarray([_world_pose(link) for _, links in self._observation_links for link in links])
        tips = _fingertip_poses(distals, self._observation_tip_offsets).reshape(len(SIDES), len(FINGERS), 7)
        if self.runtime_scene is not None:
            robot = RobotObservation(self._ticks * PHYSICS_DT, time.time_ns(),
                np.asarray(hands), np.asarray(arms), palms, tips,
                bool(self._robot_contact or self._has_robot_contact()))
            return StepObservation(robot, self._task_observations(),
                                   {name: obj.pose() for name, obj in self.objects.items()})
        state = self.gamepad.gamepad_state()
        observation = Observation(
            sim_time_s=self._ticks * PHYSICS_DT, wall_time_ns=time.time_ns(),
            hand_q=np.asarray(hands), arm_q=np.asarray(arms),
            palm_pose_world=palms, fingertip_pose_world=tips,
            gamepad_signal=np.asarray(state.values, float), gamepad_mask=np.asarray(state.available_mask, bool),
            control_joint_positions=self.gamepad.joint_positions(),
            robot_contact=bool(self._robot_contact or self._has_robot_contact()), backend=self.name)
        observation.validate()
        return observation

    def set_object_state(self, name, pose, twist=None):
        self.objects[name].set_state(pose, twist)

    def _task_observations(self):
        result = {}
        raw = {c['name']: c for c in self.runtime_scene.task.get('observations', [])}
        for channel in self.runtime_scene.channels:
            obj = self.objects[channel.object]
            value = channel_type(channel.kind).observe_sapien(self, obj, channel, raw, globals())
            result[channel.name] = value
        return result

    def snapshot_motion_state(self):
        """Observable physical and controller state; PhysX solver warm-start is not portable."""
        if self.runtime_scene is not None:
            return dict(workbench=dict(backend=self.name, ticks=self._ticks,
                requested_time=float(self._requested_time), robot_contact=self._robot_contact,
                robots={s: dict(q=r.get_qpos().tolist(), v=r.get_qvel().tolist()) for s, r in self.robots.items()},
                motion=None if self.motion is None else self.motion.snapshot(),
                applied_reference=copy.deepcopy(self.applied_reference)),
                task={name: obj.snapshot() for name, obj in self.objects.items()})
        return dict(version=SAPIEN_SNAPSHOT_VERSION,backend=self.name,ticks=self._ticks,requested_time=float(self._requested_time),
            robots={s:dict(q=self.robots[s].get_qpos().tolist(),v=self.robots[s].get_qvel().tolist()) for s in SIDES},
            gamepad=dict(q=self.gamepad.articulation.get_qpos().tolist(),v=self.gamepad.articulation.get_qvel().tolist()),
            motion=self.motion.snapshot(),applied_reference=copy.deepcopy(self.applied_reference))

    def restore_motion_state(self,state):
        if self.runtime_scene is not None:
            workbench = state['workbench']
            self._reset_robot_pose()
            for side, robot in self.robots.items():
                robot.set_qpos(np.asarray(workbench['robots'][side]['q']))
                robot.set_qvel(np.asarray(workbench['robots'][side]['v']))
            for name, obj in self.objects.items():
                obj.restore(state['task'][name])
            self._ticks = workbench['ticks']
            self._requested_time = exact_time(workbench['requested_time'])
            self._robot_contact = workbench['robot_contact']
            if self.motion is not None:
                self.motion.restore(workbench['motion'])
                self._apply_targets(self.motion.commands())
            self.applied_reference = copy.deepcopy(workbench['applied_reference'])
            for key, values in self.applied_reference.items():
                side, kind = key.split('_', 1)
                names = getattr(self.spec, side+'_arm').joint_names if kind == 'arm' else [
                    ('right_' if side == 'right' else '')+n for n in G20_JOINT_NAMES]
                for name, value in zip(names, values):
                    self.joints[side][name].set_drive_target(float(value))
            return
        if state['version']!=SAPIEN_SNAPSHOT_VERSION or state['backend']!=self.name:raise ValueError('incompatible physical snapshot')
        for side in SIDES:
            self.robots[side].set_qpos(np.array(state['robots'][side]['q']))
            self.robots[side].set_qvel(np.array(state['robots'][side]['v']))
        self.gamepad.articulation.set_qpos(np.array(state['gamepad']['q']))
        self.gamepad.articulation.set_qvel(np.array(state['gamepad']['v']))
        self._ticks=state['ticks'];self._requested_time=exact_time(state['requested_time'])
        self.motion.restore(state['motion'])
        self._apply_targets(self.motion.commands())
        self.applied_reference=copy.deepcopy(state['applied_reference'])

    def close(self):
        self.gamepad = None
        self.objects.clear()
        self.links.clear()
        self._observation_links.clear()
        self._target_writers.clear()
        self.joints.clear()
        self.robots.clear()
        self._robot_entities.clear()
        self._fixed_actors.clear()
        self.scene = None
