"""Implicit 1 ms, one-contact dynamics for an isolated free-controller press."""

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
                 drives, limits, gravity, geometry, travel, on, off, friction, *, analog=False):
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

    def _step(self, q, v, target, stiffness, gravity, jacobian, gap):
        low, high = self.limits.T
        # M5 mechanics.py eliminates a cap velocity when it reaches a stop.
        # M4 ruling5/dynamics.py extends elimination to both rocker axes.
        stops = {}
        capped = np.zeros(len(self.drives))
        for _ in range(1 + 3 * len(self.drives)):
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
            speed = float(jacobian[0] @ free)
            closing = jacobian @ free
            closing[0] += gap / DT
            impulse = np.zeros(3)
            velocity = free
            if closing[0] > 0.:
                impulse = contact_impulse(jacobian @ constrained @ jacobian.T, closing,
                                          self.static_friction, self.dynamic_friction)
                velocity = free - constrained @ jacobian.T @ impulse
            position = q + DT * velocity
            cap_position = position[self.active_control]
            cap_effort = (stiffness * (target - position) - self.damping * velocity)[self.active_control]
            new_capped = np.where(np.abs(cap_effort) > self.force_limits,
                                  np.clip(cap_effort, -self.force_limits, self.force_limits), 0.)
            correction = (np.clip(cap_position, low, high) - q[self.active_control]) / DT
            # A stop whose reaction pulls the cap interior is inactive.
            uncapped_force = (self.mass @ (velocity - v) + jacobian.T @ impulse) / DT
            applied = (stiffness * (target - position) - self.damping * velocity + gravity)
            applied[self.active_control] = np.clip(cap_effort, -self.force_limits, self.force_limits) + gravity[self.active_control]
            reaction = uncapped_force - applied
            new_stops = {}
            for index, column in enumerate(self.active_control):
                if column in stops:
                    stop = q[column] + DT * stops[column]
                    if ((stop <= low[index] + 1e-12 and reaction[column] >= -1e-10)
                            or (stop >= high[index] - 1e-12 and reaction[column] <= 1e-10)):
                        new_stops[column] = stops[column]
                elif cap_position[index] < low[index] or cap_position[index] > high[index]:
                    new_stops[column] = correction[index]
            if np.array_equal(new_capped, capped) and new_stops == stops:
                return position, velocity, impulse, speed
            stops, capped = new_stops, new_capped
        raise ValueError("control effort/stop active set did not converge")

    def evaluate(self, q_ref, ticks, *, initial_control=None, initial_state=None):
        """Propagate N ticks from equilibrium or a complete diagnostic (q, v)."""
        if initial_state is None:
            initial = self.equilibrium() if initial_control is None else np.asarray(initial_control, float)
            q = np.r_[self.robot_q, initial]
            v = np.zeros_like(q)
            if self.geometry(q)[1] > 0.:
                raise ValueError("expected a separated robot equilibrium")
        else:
            q, v = (np.asarray(value, float).copy() for value in initial_state)
            initial = q[self.robot_dofs:]
        states = [drive.released for drive in self.drives]
        displacement = [initial.copy()]
        travels = [self.travel(initial)]
        previous_contact = False
        peak_force = approach_speed = 0.
        for tick in range(1, ticks + 1):
            settings = [drive.drive(state, position)
                        for drive, state, position in zip(self.drives, states, q[self.robot_dofs:])]
            k, control_target, states = zip(*settings)
            stiffness = np.r_[self.stiffness, k]
            target = np.r_[self.robot_q[:self.arm_dofs], q_ref(tick * DT), control_target]
            gravity = np.r_[np.zeros(self.robot_dofs), self.gravity(q[self.robot_dofs:])]
            jacobian, gap = self.geometry(q)
            q, v, impulse, speed = self._step(q, v, target, stiffness, gravity, jacobian, gap)
            contact = impulse[0] > 0.
            if contact and not previous_contact:
                approach_speed = max(approach_speed, speed)
            peak_force = max(peak_force, np.linalg.norm(impulse) / DT)
            previous_contact = contact
            displacement.append(q[self.robot_dofs:].copy())
            travels.append(self.travel(displacement[-1]))
        travel = np.asarray(travels)
        pressed = False
        states = []
        for value in travel:
            pressed = value >= (self.off if pressed else self.on)
            states.append(pressed)
        edges = np.diff(np.asarray(states, dtype=np.int8), prepend=0)
        return ContactTrace(np.asarray(displacement), travel, travel.copy() if self.analog else np.asarray(states, float),
                            tuple(int(tick) for tick in np.flatnonzero(edges > 0)),
                            tuple(int(tick) for tick in np.flatnonzero(edges < 0)),
                            float(peak_force), approach_speed)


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
        self.manifest = json.loads(path.read_text())
        self.controller_xml = ET.parse(path.with_name("mobility.urdf")).getroot()
        motion = (load_motion_contract(profile) if resources is None else
                  motion_from_dict(json.loads((Path(resources) / self.manifest["motion_contract"]).read_text()), profile))
        self.signal_controller = motion.signal_controller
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

    def predictor(self, side, play_q, entry, q_hover, away, *, cap_point=None, cap_normal=None):
        """Build one reduced model at the posture and its commanded finger pose.

        Optional cap witness coordinates are in the control link frame and are
        useful when the two material witnesses were recorded independently.
        """
        control = entry.control
        if control in STICK_CONTROLS:
            raise ValueError(f"{control}: no validated model")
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

        description = self.geometry.controls[control]
        channel = description["channel"]
        names = ("dpad_horizontal", "dpad_vertical") if control.startswith("dpad_") else (description["joint"],)
        mechanism = ControlMechanism(self.controller_xml, names, description["link"], self.geometry.pose, self.gravity)
        indices = [self.control_names.index(name) for name in names]
        mass = block_diag(robot_mass, self.control_mass[np.ix_(indices, indices)])
        drives = []
        for name in names:
            record, relay = self.drive_records[name], self.relays.get(name)
            drives.append(ControlDrive(record.stiffness, record.damping, record.target,
                                       record.force_limit if relay is None else relay.force_limit, relay))
        limits = [self.control_limits[name] for name in names]
        frame = mechanism.frames(np.zeros(len(names)))[0]
        base = pose_to_matrix(arm.base_pose)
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

        def geometry(q):
            split = len(chain.active)
            point, _, robot_motion = chain.point(q[:split], base, entry.contact_point)
            robot_jacobian = Chain.jacobian(robot_motion, point, None, split)[0]
            frame, cap_motion, _ = mechanism.frames(q[split:])
            rotation, origin = frame[:3, :3], frame[:3, 3]
            normal = rotation @ cap_normal
            gap = normal @ (point - origin - rotation @ cap_point)
            # M4 moving-witness Jacobian at the finger point differentiates
            # the moving cap plane as well as the two material velocities.
            cap_jacobian = mechanism.jacobian(cap_motion, point)
            return contact_basis(normal) @ np.column_stack((robot_jacobian, -cap_jacobian)), gap

        def travel(q):
            values = dict.fromkeys(self.control_limits, 0.)
            values.update(zip(names, q, strict=True))
            return self.signal_controller.encode_travel(values)[channel]

        analog = control in TRIGGERS
        # xgp v0.6.0 digital encoding is stateless. Electrical off and on
        # share the same threshold. The mechanical relay remains hysteretic.
        threshold = PRESS_POINT if analog else self.signal_controller.contact_thresholds[channel]
        return ContactDynamics(mass, np.r_[play_q, q_hover], arm_count, stiffness, damping,
                               drives, limits, mechanism.weight, geometry, travel, threshold, threshold,
                               self.friction, analog=analog)
