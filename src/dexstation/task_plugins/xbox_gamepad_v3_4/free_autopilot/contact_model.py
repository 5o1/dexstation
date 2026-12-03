"""Shared 1 ms implicit unilateral contact dynamics for free-controller presses."""

from dataclasses import dataclass
from hashlib import sha256
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import numpy as np
from scipy.linalg import block_diag
from scipy.optimize import brentq, root

from dexstation.control.joint_motion import JointMotion, limits_from_spec
from dexstation.model.kinematics import Chain, _origin, _rotation
from dexstation.model.mechanics import urdf_mass_matrix
from dexstation.model.physics import simulation_mechanics
from dexstation.model.robot_description import compose_robot_urdf
from dexstation.model.spec import pose_to_matrix

from ..autopilot_ik import FINGER_JOINTS, GamepadGeometry
from ..benchmark.qte.decode import PRESS_POINT
from ..benchmark.qte.trials import PHYSICS_DT
from .library import STICK_CONTROLS, TRIGGERS

DT = PHYSICS_DT


@dataclass(frozen=True)
class ContactTrace:
    """Index zero is the initial state. Indices 1..N are completed step ticks."""

    displacement: np.ndarray
    travel: np.ndarray
    signal: np.ndarray
    rises: tuple[int, ...]
    falls: tuple[int, ...]
    peak_force_n: float
    approach_speed_m_s: float
    contact_force_nt: np.ndarray | None = None
    contact_gap_m: np.ndarray | None = None
    robot_position: np.ndarray | None = None

    @property
    def first_rise_tick(self):
        return self.rises[0] if self.rises else None


def contact_basis(normal):
    tangent = np.eye(3)[np.argmin(np.abs(normal))]
    tangent -= normal * (normal @ tangent)
    tangent /= np.linalg.norm(tangent)
    return np.array([normal, tangent, np.cross(normal, tangent)])


def contact_impulse(matrix, closing, static_friction, dynamic_friction):
    # M5 mechanics.py, one resultant with an implicit sliding direction.
    impulse = np.linalg.solve(matrix, closing)
    if impulse[0] >= 0 and np.linalg.norm(impulse[1:]) <= static_friction * impulse[0]:
        return impulse
    if dynamic_friction == 0:
        return np.array([closing[0] / matrix[0, 0], 0., 0.])

    def trial(multiplier):
        return np.linalg.solve(matrix + np.diag([0., multiplier, multiplier]), closing)

    def excess(multiplier):
        value = trial(multiplier)
        return np.linalg.norm(value[1:]) - dynamic_friction * value[0]

    high = np.linalg.norm(matrix)
    while excess(high) > 0:
        high *= 2
    return trial(brentq(excess, 0., high, xtol=1e-11))


@dataclass(frozen=True)
class ControlDrive:
    stiffness: float
    damping: float
    target: float
    force_limit: float
    relay: object = None

    def drive(self, state, position):
        if self.relay is None:
            return self.stiffness, self.target, state
        from xbox_gamepad_physics.robotwin import snap

        state = snap.advance(self.relay, *state, position)
        stiffness, target = snap.drive_of(self.relay, *state)
        return stiffness, target, state

    @property
    def released(self):
        if self.relay is None:
            return None
        from xbox_gamepad_physics.robotwin.snap import RELEASED

        return RELEASED, 1


class ContactDynamics:
    """Reduced plant shared by the runtime-posture and historical evaluations.

    Geometry returns a 3-by-N relative twist Jacobian in contact coordinates
    and penetration (positive into the cap). Robot passive forces are canceled.
    The caller supplies one finger reference for each completed tick, starting
    with tick 1. Robot coordinates precede the control coordinates.
    """

    def __init__(self, mass, robot_q, arm_dofs, stiffness, damping,
                 drives, limits, gravity, geometry, travel, on, off, friction, *, analog=False, cone=None):
        self.mass = np.asarray(mass, float)
        self.robot_q = np.asarray(robot_q, float)
        self.arm_dofs = arm_dofs
        self.stiffness = np.asarray(stiffness, float)
        self.damping = np.r_[damping, [drive.damping for drive in drives]]
        self.drives, self.limits = tuple(drives), np.asarray(limits, float)
        self.gravity, self.geometry, self.travel = gravity, geometry, travel
        self.on, self.off = on, off
        self.static_friction, self.dynamic_friction = friction
        self.analog = analog
        self.cone = cone
        self.robot_dofs = len(self.robot_q)
        self.active_control = np.arange(self.robot_dofs, len(self.mass))
        self.force_limits = np.array([drive.force_limit for drive in self.drives])
        self.operators = {}

    def equilibrium(self):
        released = [drive.drive(drive.released, 0.)[:2] for drive in self.drives]
        stiffness, target = np.asarray(released).T
        low, high = self.limits.T

        def residual(q):
            return q - np.clip(target + self.gravity(q) / stiffness, low, high)

        result = root(residual, np.clip(target, low, high), tol=1e-10)
        if np.linalg.norm(residual(result.x), ord=np.inf) > 1e-10:
            raise ValueError("unloaded control equilibrium did not converge")
        return np.clip(result.x, low, high)

    def _operator(self, stiffness, damping, stopped):
        key = (tuple(stiffness), tuple(damping), tuple(stopped))
        if key not in self.operators:
            inverse = np.linalg.inv(self.mass + DT * np.diag(damping + DT * stiffness))
            project = inverse[:, stopped] @ np.linalg.inv(inverse[np.ix_(stopped, stopped)])
            self.operators[key] = inverse, project, inverse - project @ inverse[stopped]
        return self.operators[key]

    def _contact_velocity(self, free, inverse, jacobian, gap):
        """The same M5 patch solve, iterated over the patches of a shared plant."""
        rows = np.atleast_2d(jacobian).reshape(-1, 3, len(free))
        penetration = np.atleast_1d(gap)
        response = inverse @ rows.transpose(0, 2, 1)
        delassus = rows @ response
        speed = rows[:, 0] @ free
        impulses = np.zeros((len(rows), 3))
        velocity = free.copy()
        for _ in range(1 if len(rows) == 1 else 80):
            previous = impulses.copy()
            for i, row in enumerate(rows):
                trial = velocity + response[i] @ impulses[i]
                closing = row @ trial
                closing[0] += penetration[i] / DT
                impulses[i] = (contact_impulse(delassus[i], closing, self.static_friction, self.dynamic_friction)
                               if closing[0] > 0. else 0.)
                velocity = trial - response[i] @ impulses[i]
            if len(rows) == 1 or np.max(np.abs(previous - impulses)) < 1e-10:
                return velocity, impulses, speed
        raise ValueError("multiple contact impulses did not converge")

    def _step(self, q, v, target, stiffness, gravity, jacobian, gap, *, prescribed=None):
        low, high = self.limits.T
        # M5 mechanics.py eliminates a cap velocity when it reaches a stop.
        # M4 ruling5/dynamics.py extends elimination to both rocker axes.
        prescribed = {} if prescribed is None else prescribed
        stops = prescribed.copy()
        capped = np.zeros(len(self.drives))
        cone_row = None
        for _ in range(1 + 3 * len(self.drives) + (12 if self.cone is not None else 0)):
            limited = self.active_control[capped != 0]
            k, d = stiffness.copy(), self.damping.copy()
            k[limited], d[limited] = 0., 0.
            effort = k * (target - q)
            effort[self.active_control] += capped
            rhs = self.mass @ v + DT * (effort + gravity)
            fixed = list(stops)
            inverse, project, constrained = self._operator(k, d, fixed)
            free = inverse @ rhs
            free += project @ (np.array(list(stops.values())) - free[fixed])
            if cone_row is not None:
                row, boundary = cone_row
                response = constrained @ row
                compliance = row @ response
                free += response * ((boundary - row @ free) / compliance)
                constrained = constrained - np.outer(response, response) / compliance
            velocity, impulse, speed = self._contact_velocity(free, constrained, jacobian, gap)
            position = q + DT * velocity
            cap_position = position[self.active_control]
            cap_effort = (stiffness * (target - position) - self.damping * velocity)[self.active_control]
            new_capped = np.where(np.abs(cap_effort) > self.force_limits,
                                  np.clip(cap_effort, -self.force_limits, self.force_limits), 0.)
            correction = (np.clip(cap_position, low, high) - q[self.active_control]) / DT
            # A stop whose reaction pulls the cap interior is inactive.
            uncapped_force = (self.mass @ (velocity - v) + jacobian.reshape(-1, len(q)).T @ impulse.ravel()) / DT
            applied = (stiffness * (target - position) - self.damping * velocity + gravity)
            applied[self.active_control] = np.clip(cap_effort, -self.force_limits, self.force_limits) + gravity[self.active_control]
            reaction = uncapped_force - applied
            new_stops = prescribed.copy()
            for index, column in enumerate(self.active_control):
                if column in stops:
                    stop = q[column] + DT * stops[column]
                    if ((stop <= low[index] + 1e-12 and reaction[column] >= -1e-10)
                            or (stop >= high[index] - 1e-12 and reaction[column] <= 1e-10)):
                        new_stops[column] = stops[column]
                elif cap_position[index] < low[index] or cap_position[index] > high[index]:
                    new_stops[column] = correction[index]
            cone_changed = False
            if self.cone is not None:
                clearance, gradient = self.cone(position)
                if cone_row is not None:
                    cone_reaction = reaction @ cone_row[0] / (cone_row[0] @ cone_row[0])
                if cone_row is not None and cone_reaction < -1e-10:
                    cone_row, cone_changed = None, True
                elif clearance < -1e-10:
                    cone_row, cone_changed = (gradient, gradient @ velocity - clearance / DT), True
            if not cone_changed and np.array_equal(new_capped, capped) and new_stops == stops:
                return position, velocity, impulse, speed
            # Changing a stop changes compliance. Solve the drives with the
            # new stop before deciding which drive efforts are saturated.
            if cone_changed or new_stops != stops:
                new_capped.fill(0.)
            # Opposite saturation signs bracket the linear drive segment.
            new_capped[capped * new_capped < 0.] = 0.
            stops, capped = new_stops, new_capped
        raise ValueError("control effort/stop active set did not converge")

    def evaluate(self, q_ref, ticks, *, initial_control=None, initial_state=None, arm_ref=None,
                 measured_arm=None, measured_finger=None, record_contact=False):
        """Propagate N ticks from equilibrium or a complete diagnostic (q, v)."""
        if initial_state is None:
            initial = self.equilibrium() if initial_control is None else np.asarray(initial_control, float)
            q = np.r_[self.robot_q, initial]
            v = np.zeros_like(q)
            if np.any(np.asarray(self.geometry(q)[1]) > 0.):
                raise ValueError("expected a separated robot equilibrium")
        else:
            q, v = (np.asarray(value, float).copy() for value in initial_state)
            initial = q[self.robot_dofs:]
        states = [drive.released for drive in self.drives]
        displacement = [initial.copy()]
        travels = [self.travel(initial)]
        previous_contact = False
        peak_force = approach_speed = 0.
        histories, forces, gaps = [q[:self.robot_dofs].copy()], [], []
        for tick in range(1, ticks + 1):
            settings = [drive.drive(state, position)
                        for drive, state, position in zip(self.drives, states, q[self.robot_dofs:])]
            k, control_target, states = zip(*settings)
            stiffness = np.r_[self.stiffness, k]
            arm = self.robot_q[:self.arm_dofs] if arm_ref is None else arm_ref(tick * DT)
            target = np.r_[arm, q_ref(tick * DT), control_target]
            gravity = np.r_[np.zeros(self.robot_dofs), self.gravity(q[self.robot_dofs:])]
            jacobian, gap = self.geometry(q)
            prescribed = {}
            for start, stop, measurement in ((0, self.arm_dofs, measured_arm),
                                             (self.arm_dofs, self.robot_dofs, measured_finger)):
                if measurement is not None:
                    speed = (measurement(tick * DT) - q[start:stop]) / DT
                    prescribed.update(zip(range(start, stop), speed, strict=True))
            q, v, impulse, speed = self._step(q, v, target, stiffness, gravity, jacobian, gap,
                                              prescribed=prescribed)
            contact = impulse[:, 0] > 0.
            approach_speed = max(approach_speed, float(speed[contact & ~np.asarray(previous_contact)].max(initial=0.)))
            peak_force = max(peak_force, float(np.linalg.norm(impulse, axis=1).max()) / DT)
            previous_contact = contact
            if record_contact:
                histories.append(q[:self.robot_dofs].copy())
                forces.append(impulse / DT)
                gaps.append(np.atleast_1d(gap))
            displacement.append(q[self.robot_dofs:].copy())
            travels.append(self.travel(displacement[-1]))
        travel = np.asarray(travels)
        evidence = (np.asarray(forces), np.asarray(gaps), np.asarray(histories)) if record_contact else (None,) * 3
        if travel.ndim == 2:
            return ContactTrace(np.asarray(displacement), travel, travel, (), (), peak_force, approach_speed,
                                *evidence)
        pressed = False
        states = []
        for value in travel:
            pressed = value >= (self.off if pressed else self.on)
            states.append(pressed)
        edges = np.diff(np.asarray(states, dtype=np.int8), prepend=0)
        return ContactTrace(np.asarray(displacement), travel, travel.copy() if self.analog else np.asarray(states, float),
                            tuple(int(tick) for tick in np.flatnonzero(edges > 0)),
                            tuple(int(tick) for tick in np.flatnonzero(edges < 0)),
                            float(peak_force), approach_speed, *evidence)


class ControlMechanism:
    """URDF control transforms, point Jacobian, and uncompensated pad weight."""

    def __init__(self, xml, names, tip, base, gravity):
        joints = {joint.find("child").get("link"): joint for joint in xml.findall("joint")}
        indices = {name: i for i, name in enumerate(names)}
        links = {link.get("name"): link for link in xml.findall("link")}
        chain = []
        while tip in joints:
            joint = joints[tip]
            axis = joint.find("axis")
            index = indices.get(joint.get("name"))
            if index is None and joint.get("type") != "fixed":
                raise ValueError(f"unexpected movable control ancestor {joint.get('name')}")
            axis = None if axis is None else np.fromstring(axis.get("xyz"), sep=" ")
            raw = links[tip].find("inertial")
            inertial = None if raw is None else (_origin(raw)[:3, 3], float(raw.find("mass").get("value")))
            chain.append((_origin(joint), index, joint.get("type"), axis, inertial))
            tip = joint.find("parent").get("link")
        self.chain = chain[::-1]
        self.base, self.gravity, self.size = base, gravity, len(names)

    def frames(self, q):
        pose, motions, centers = self.base, [], []
        for origin, index, kind, axis, inertial in self.chain:
            pose = pose @ origin
            if index is not None:
                motions.append((kind, pose[:3, :3] @ axis, pose[:3, 3].copy(), index))
                if kind == "prismatic":
                    pose[:3, 3] += motions[-1][1] * q[index]
                else:
                    pose[:3, :3] = pose[:3, :3] @ _rotation(axis, q[index])
            if inertial is not None:
                local, mass = inertial
                centers.append((pose[:3, :3] @ local + pose[:3, 3], mass, len(motions)))
        return pose, motions, centers

    def jacobian(self, motions, point):
        matrix = np.zeros((3, self.size))
        for kind, axis, pivot, index in motions:
            matrix[:, index] = axis if kind == "prismatic" else np.cross(axis, point - pivot)
        return matrix

    def weight(self, q):
        _, motions, centers = self.frames(q)
        return sum((self.jacobian(motions[:count], center).T @ (mass * self.gravity)
                    for center, mass, count in centers), np.zeros(self.size))


@dataclass(frozen=True)
class ContactWitness:
    control: str
    point: tuple
    normal: tuple
    style: str = "any"


@dataclass(frozen=True)
class PlaneSurface:
    """The planar approximation used for the original T3 evaluation."""

    point: np.ndarray
    outward: np.ndarray

    def closest(self, local):
        return local, self.outward, self.outward @ (self.point - local)


class AssetControl:
    """A measured mechanism's URDF kinematics and asset-owned drive law."""

    def __init__(self, scene, control):
        self.control = control
        geometry_control = {"l3": "ls", "r3": "rs"}.get(control, control)
        description = scene.geometry.controls[geometry_control]
        link = description["link"]
        is_stick = control in STICK_CONTROLS
        self.shaft = None
        if is_stick:
            self.shaft, = [item for item in scene.motion_contract.joint_space_constraints
                           if item["type"] == "shaft_tilt_limit" and item["moving_link"] == link]
            self.names = (f"{link}_click", *self.shaft["joint_ids"])
        elif control.startswith("dpad_"):
            self.names = ("dpad_horizontal", "dpad_vertical")
        else:
            self.names = (description["joint"],)
        self.mechanism = ControlMechanism(scene.controller_xml, self.names, link, scene.geometry.pose, scene.gravity)
        options = scene.manifest["backend_options"]["robotwin"]
        friction = options.get("joint_friction_params", {})
        mapping = options.get("joint_friction_viscous_mapping")
        self.preload = np.array([options.get("stick_click_preload", {}).get("generalized_preload_n", {}).get(n, 0.)
                                 for n in self.names])
        drives = []
        for name in self.names:
            item = scene.drive_records[name]
            relay = scene.relays.get(name)
            additional_damping = (friction[name]["viscous"]["value"]
                                  if mapping == "drive_damping" and name in friction else 0.)
            damper = item.damping + additional_damping
            drives.append(ControlDrive(item.stiffness, damper, item.target,
                                       item.force_limit if relay is None else relay.force_limit, relay))
        self.drives = tuple(drives)
        indices = [scene.control_names.index(name) for name in self.names]
        self.mass = scene.control_mass[np.ix_(indices, indices)]
        self.limits = np.asarray([scene.control_limits[n] for n in self.names])
        self.coordinate_limits = self.limits.copy()
        if is_stick:
            # The native D6 circular stop owns tilt. Its cardinal extrema
            # already equal the nominal rectangular joint bounds.
            self.limits[1:] = [-np.inf, np.inf]
            rotation = scene.geometry.pose[:3, :3]
            self.reference_axis = rotation @ np.asarray(self.shaft["reference_axis"])
            self.cap_axis = np.asarray(self.shaft["moving_axis"])
            self.max_angle = self.shaft["max_angle_rad"]
        self.link = link

    def load(self, q):
        return self.mechanism.weight(q) + self.preload

    def spring_effort(self, q):
        return np.array([drive.stiffness * (drive.target - position)
                         for drive, position in zip(self.drives, q)])

    def click_effort(self, q):
        """Return the outward load required to hold the click coordinate."""
        return -(self.spring_effort(q) + self.load(q))[0]

    def cone(self, q):
        pose, motions, _ = self.mechanism.frames(q)
        axis = pose[:3, :3] @ self.cap_axis
        derivative = np.zeros(len(self.names))
        for kind, direction, _, index in motions:
            if kind == "revolute":
                derivative[index] = self.reference_axis @ np.cross(direction, axis)
        return self.reference_axis @ axis - np.cos(self.max_angle), derivative


class ReplayGeometry:
    """Material point on the selected fingertip, with a moving cap witness."""

    def __init__(self, chain, base, controls, witnesses, slices, surfaces, *, witness_override=None):
        self.chain, self.base = chain, base
        self.robot_dofs = len(chain.active)
        self.patches = [(w, controls[w.control], slices[w.control], surfaces[w.control]) for w in witnesses]
        self.witness_override = witness_override
        self.tick = 0

    def __call__(self, q):
        rows, gaps = [], []
        overrides = {} if self.witness_override is None else self.witness_override(self.tick)
        for nominal, control, columns, surface in self.patches:
            witness = overrides.get(nominal.control, nominal)
            point, tip, robot_motion = self.chain.point(q[:self.robot_dofs], self.base, witness.point)
            pad, pad_motion, _ = control.mechanism.frames(q[columns])
            axis, origin = pad[:3, :3], pad[:3, 3]
            cap_local, outward, gap = surface.closest(axis.T @ (point - origin))
            cap_point = origin + axis @ cap_local
            inward = -(axis @ outward)
            if not isinstance(surface, PlaneSurface):
                finger_normal = tip[:3, :3] @ np.asarray(witness.normal)
                if inward @ finger_normal <= 0.:
                    gap = -np.inf
            jacobian = np.zeros((3, len(q)))
            jacobian[:, :self.robot_dofs] = Chain.jacobian(robot_motion, point, None, self.robot_dofs)[0]
            jacobian[:, columns] = -control.mechanism.jacobian(pad_motion, cap_point)
            rows.append(contact_basis(inward) @ jacobian)
            gaps.append(gap)
        return np.asarray(rows), np.asarray(gaps)


class ContactScene:
    """Presolve immutable bench inputs without creating or stepping a physics scene."""

    def __init__(self, spec, profile="full_controls", *, resources=None):
        import sapien
        from xbox_gamepad_physics.motion import load_motion_contract, motion_from_dict
        from xbox_gamepad_physics.resources import resource_path
        from xbox_gamepad_physics.robotwin import snap

        self.spec = spec
        self.geometry = GamepadGeometry(spec)
        config = sapien.physx.get_scene_config()
        overrides = spec.sapien_scene or {}
        self.gravity = np.asarray(overrides.get("gravity", config.gravity), float)
        self.bounce_threshold = float(overrides.get("bounce_threshold", config.bounce_threshold))
        self.motion = JointMotion(spec, "station", limits=limits_from_spec(spec))
        pair, = [pair for pair in simulation_mechanics(spec)["contact"]["pairs"]
                 if set(pair["materials"]) == {"fingertip", "controller"}]
        self.friction = pair["static_friction"]["value"], pair["dynamic_friction"]["value"]
        path = (resource_path("robotwin", profile, prepare=False) if resources is None else
                Path(resources) / "robotwin" / profile / "manifest.json")
        self.asset_directory = path.parent
        self.manifest = json.loads(path.read_text())
        self.controller_xml = ET.parse(path.with_name("mobility.urdf")).getroot()
        motion = (load_motion_contract(profile) if resources is None else
                  motion_from_dict(json.loads((Path(resources) / self.manifest["motion_contract"]).read_text()), profile))
        self.signal_controller = motion.signal_controller
        self.motion_contract = motion
        self.drive_records = {item["name"]: SimpleNamespace(**item) for item in self.manifest["joint_dynamics"]}
        self.control_limits = {joint.name: (joint.lower, joint.upper) for joint in motion.joints}
        self.control_mass, self.control_names = urdf_mass_matrix(
            self.controller_xml, dict.fromkeys(self.control_limits, 0.))
        self.relays = {law.joint: law for law in snap.snap_laws(
            snap.packaged_snap_record(), self.control_limits, self.drive_records)}
        self.urdfs = {}
        self.parameter_sources = dict(
            integration="M5 mechanics.py, 1 ms backward Euler; M4 Ruling 5 moving contact and two rocker axes",
            robot_inertia="composed URDF, workbench hand mass normalization, native URDF mimic and motion-profile armature",
            robot_drives="station motion profile and workbench arm stiffness / home critical damping derivation",
            robot_gravity="sapien_physics.py applies gravity and Coriolis/centrifugal compensation each tick",
            controller=f"resources/robotwin/{profile}/manifest.json sha256 {sha256(path.read_bytes()).hexdigest()}", trigger="asset placeholder lower-stop preload, linear hinge spring and damping",
            contact="workbench mechanics.simulation.contact; one zero-rest-gap material witness",
            bounce_threshold="effective SAPIEN scene configuration", friction=list(self.friction),
            bounce_threshold_m_s=self.bounce_threshold, gravity_m_s2=self.gravity.tolist())

    def _robot(self, side, finger):
        if side not in self.urdfs:
            with tempfile.TemporaryDirectory(prefix="free-contact-") as directory:
                path = compose_robot_urdf(self.spec, Path(directory) / "robot.urdf", side)
                self.urdfs[side] = path.read_bytes()
        prefix = "right_" if side == "right" else ""
        xml = ET.fromstring(self.urdfs[side])
        with tempfile.TemporaryDirectory(prefix="free-contact-") as directory:
            path = Path(directory) / "robot.urdf"
            path.write_bytes(self.urdfs[side])
            chain = Chain(path, prefix + finger + "_distal")
        return xml, chain

    def robot_reduction(self, side, play_q, entry, q_hover, away):
        arm = getattr(self.spec, side + "_arm")
        xml, chain = self._robot(side, entry.finger)
        arm_count = len(play_q)
        prefix = "right_" if side == "right" else ""
        positions = dict(zip(arm.joint_names, play_q))
        for finger, q in away.items():
            positions.update(zip((prefix + name for name in FINGER_JOINTS[finger]), q, strict=True))
        positions.update(zip(chain.active[arm_count:], entry.finger_q, strict=True))
        joints = {joint.get("name"): joint for joint in xml.findall("joint") if joint.get("type") != "fixed"}
        for name, joint in joints.items():
            mimic = joint.find("mimic")
            if mimic is not None:
                positions[name] = (float(mimic.get("multiplier", 1.)) * positions[mimic.get("joint")]
                                   + float(mimic.get("offset", 0.)))
        mass, names = urdf_mass_matrix(xml, positions)
        projection = np.zeros((len(names), len(chain.active)))
        parameters = self.motion.drive_parameters(side, backend="sapien")
        for row, name in enumerate(names):
            mimic = joints[name].find("mimic")
            source = name if mimic is None else mimic.get("joint")
            if source in chain.active:
                projection[row, chain.active.index(source)] = 1. if mimic is None else float(mimic.get("multiplier", 1.))
        armature = np.r_[parameters["arm"]["armature"], parameters["hand"]["armature"]]
        # M2 arm_section.py: the mimic follower contributes inertia and
        # armature, with its drive disconnected by apply_joint_model().
        robot_mass = projection.T @ (mass + np.diag(armature)) @ projection
        stiffness, damping = [np.r_[parameters["arm"][key],
                                   np.repeat(parameters["hand"][key][0], len(q_hover))]
                              for key in ("stiffness", "damping")]
        return robot_mass, stiffness, damping, chain, pose_to_matrix(arm.base_pose)

    def predictor(self, side, play_q, entry, q_hover, away, *, cap_point=None, cap_normal=None):
        """Build the T3 reduced press model with its optional archived cap witness."""
        control = entry.control
        if control in STICK_CONTROLS:
            raise ValueError(f"{control}: no validated model")
        robot_mass, stiffness, damping, chain, base = self.robot_reduction(side, play_q, entry, q_hover, away)
        arm_count = len(play_q)
        description = self.geometry.controls[control]
        channel = description["channel"]
        mechanism = AssetControl(self, control)
        names = mechanism.names
        frame = mechanism.mechanism.frames(np.zeros(len(names)))[0]
        nominal_point, push = self.geometry.target(control)
        if cap_point is None:
            cap_point = frame[:3, :3].T @ (nominal_point - frame[:3, 3])
        if cap_normal is None:
            # T1's nominal target fixes the unloaded plane, moving with the link.
            # A1 supplies the finger material point and its inward orientation.
            _, tip, _ = chain.point(np.r_[play_q, entry.finger_q], base, entry.contact_point)
            if (tip[:3, :3] @ entry.contact_normal) @ push <= 0.:
                raise ValueError(f"{control}: reach normal faces away from the cap")
            cap_normal = frame[:3, :3].T @ push
        witness = ContactWitness(control, entry.contact_point, entry.contact_normal)
        geometry = ReplayGeometry(
            chain, base, {control: mechanism}, (witness,),
            {control: slice(len(chain.active), None)},
            surfaces={control: PlaneSurface(cap_point, -cap_normal)})

        def travel(q):
            values = dict.fromkeys(self.control_limits, 0.)
            values.update(zip(names, q, strict=True))
            return self.signal_controller.encode_travel(values)[channel]

        analog = control in TRIGGERS
        # xgp v0.6.0 digital encoding is stateless. Electrical off and on
        # share the same threshold. The mechanical relay remains hysteretic.
        threshold = PRESS_POINT if analog else self.signal_controller.contact_thresholds[channel]
        return ContactDynamics(block_diag(robot_mass, mechanism.mass), np.r_[play_q, q_hover],
                               arm_count, stiffness, damping, mechanism.drives, mechanism.limits,
                               mechanism.load, geometry, travel, threshold, threshold,
                               self.friction, analog=analog)
