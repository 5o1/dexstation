"""Execute the shared QTE plan with streamed arms and open-loop finger joints."""

from dataclasses import asdict, dataclass, replace
import json
import math
from pathlib import Path
import time

import numpy as np

from dexstation.control.commands import ArmCommand, HandCommand, hand_command_from_packet
from dexstation.control.protocol import HandCommandPacket
from dexstation.examples.ar5_g20.mapping import (
    G20_JOINT_NAMES, apply_mimic_joint_positions, joint_positions_to_motor_positions,
)

from ..autopilot_ik import ArmModel, FINGER_JOINTS, HandModel, solve_point
from ..autopilot_source import gamepad_signals
from ..benchmark.qte.trials import PHYSICS_DT, PHYSICS_HZ
from . import constants as c
from .decisions import DecisionLog
from .library import SIDES, STICKS
from .motion import RESTING_STATES, StreamingArm, prepare_play_pose, scene_geometry
from .planner import QueueController, step_ramp, step_ramps
from .primitives import NO_EXECUTABLE_SCAFFOLD

SOURCE = "free_autopilot"


class FingerIKError(ValueError):
    """Both seeds missed a required hover or land target."""


@dataclass(frozen=True)
class FingerPose:
    q_away: np.ndarray
    q_hover: np.ndarray
    q_land: np.ndarray | None
    q_cmd: np.ndarray
    hover_seed: str
    land_seed: str | None
    q_switch: np.ndarray | None = None


def _path_pose(geometry, hand, palm, entry):
    path = entry.path
    rest = np.asarray(path.waypoints[0].finger_q)
    land = None if path.landing is None else np.asarray(path.landing.finger_q)
    switch = np.asarray(path.waypoints[-2].finger_q)
    approach_end = switch if land is None else land
    if entry.stick_style == "rim":
        angle = math.radians(entry.state[1])
        axis_values = {"x": math.cos(angle), "y": math.sin(angle)}
        axes = geometry.data["signal_axes"][entry.control]
        direction = [axis_values[channel[-1]] * sign for channel, sign in (axes["x"], axes["y"])]
        target, push = geometry.rim_target(entry.control, direction)
    else:
        target, push = geometry.target(entry.control)
    chain = hand.fingers[entry.finger]
    local = np.asarray(entry.contact_point)
    clearance = -c.hover_depth(entry.finger)

    def remaining(q):
        point, _, _ = chain.point(q, palm, local)
        return (target - point) @ push

    if remaining(rest) <= clearance:
        hover = rest
    elif remaining(approach_end) >= clearance:
        hover = approach_end
    else:
        lo, hi = 0., 1.
        delta = approach_end - rest
        for _ in range(40):
            mid = (lo + hi) / 2
            if remaining(rest + mid * delta) > clearance:
                lo = mid
            else:
                hi = mid
        hover = rest + hi * delta
    return FingerPose(rest, hover, land, np.asarray(entry.finger_q), "certified-path",
                      "certified-path" if land is not None else None, switch)


def prepare_finger(geometry, hand, palm, posture, entry):
    if entry.path is not None:
        return _path_pose(geometry, hand, palm, entry)
    away = np.asarray(posture.away[entry.finger])

    def solve(depth, phase):
        point, push = geometry.target(entry.control, depth=depth)
        misses = []
        for name, seed in (("away_fingers", away), ("finger_q", entry.finger_q)):
            result = solve_point(hand.fingers[entry.finger], seed, palm,
                                 np.asarray(entry.contact_point), np.asarray(entry.contact_normal), point, push,
                                 iterations=c.FINGER_IK_ITERATIONS, tolerance_m=c.FINGER_IK_TOLERANCE_M)
            if result.error_m <= c.FINGER_POSITION_TOLERANCE_M:
                return result.q, name
            misses.append(f"{name} {result.error_m * 1e3:.3f} mm")
        raise FingerIKError(f"{hand.side}/{posture.id}/{entry.control}/{entry.state}/{entry.finger}/"
                            f"{entry.contact}: {phase} IK missed ({', '.join(misses)})")

    hover, hover_seed = solve(c.hover_depth(entry.finger), "hover")
    land, land_seed = solve(c.DISH_TILT_M, "land") if entry.control in STICKS else (None, None)
    return FingerPose(away, hover, land, np.asarray(entry.finger_q), hover_seed, land_seed)


def interpolate(origin, destination, elapsed, duration):
    if elapsed <= 0.:
        return origin
    if elapsed >= duration:
        return destination
    return origin + (destination - origin) * c.smooth(elapsed / duration)


def press_along_path(pose, base, elapsed, duration, *, via_land=False):
    switch = pose.q_switch
    if switch is None:
        return interpolate(base, pose.q_cmd, elapsed, duration)
    if elapsed <= 0.:
        return base
    if elapsed >= duration:
        return pose.q_cmd
    points = (base, pose.q_land, switch, pose.q_cmd) if via_land else (base, switch, pose.q_cmd)
    segments = [(a, b - a, np.linalg.norm(b - a)) for a, b in zip(points, points[1:])]
    distance = c.smooth(elapsed / duration) * sum(length for _, _, length in segments)
    for origin, delta, length in segments:
        if distance < length:
            return origin + delta * (distance / length)
        distance -= length
    return pose.q_cmd


def finger_at(pose, steps, materialized, now):
    """Return the exact scheduled joints and the contact phase, if any."""
    if now < materialized + c.TRANSIT_S:
        return interpolate(pose.q_away, pose.q_hover, now - materialized, c.TRANSIT_S), None, None
    separate_land = pose.q_land is not None and (pose.q_switch is None or steps[0].control in STICKS)
    via_land = pose.q_land is not None and not separate_land
    for index, step in enumerate(steps):
        following = steps[index + 1] if index + 1 < len(steps) else None
        inbound, outbound = step_ramps(step, following)
        if separate_land:
            land_start = step.start - c.LAND_S
            if now < land_start:
                return pose.q_hover, None, None
            if now < step.start:
                return interpolate(pose.q_hover, pose.q_land, now - land_start, c.LAND_S), step, "land"
            base = pose.q_land
        else:
            if now < step.start:
                return pose.q_hover, None, None
            base = pose.q_hover
        if now < step.end:
            return press_along_path(pose, base, now - step.start, inbound, via_land=via_land), step, (
                "tilt" if separate_land else "press")
        if now < step.end + outbound:
            joints = (interpolate(pose.q_cmd, base, now - step.end, outbound) if pose.q_switch is None
                      else press_along_path(pose, base, step.end + outbound - now, outbound, via_land=via_land))
            return joints, step, (
                "return" if separate_land else "release")
        if separate_land and now < step.end + outbound + c.RAMP_S:
            return (interpolate(pose.q_land, pose.q_hover, now - step.end - outbound, c.RAMP_S),
                    step, "lift")
    last = steps[-1]
    tail = step_ramp(last) + (c.RAMP_S if separate_land else 0.)
    return interpolate(pose.q_hover, pose.q_away, now - last.end - tail, c.TRANSIT_S), None, None


def hand_command(side, now, targets):
    """Encode the interpolated G20 joints as the runtime's whole-unit packet."""
    joints = dict.fromkeys(G20_JOINT_NAMES, 0.)
    for finger, names in FINGER_JOINTS.items():
        joints.update(zip(names, targets[finger]))
    values = apply_mimic_joint_positions(side, [joints[name] for name in G20_JOINT_NAMES])
    motors = [float(round(value)) for value in joint_positions_to_motor_positions(side, values)]
    return hand_command_from_packet(HandCommandPacket(side, "motor", [], motors, [], [], now))


def finger_references(motion, side, finger, away, pose, steps, materialized, ticks, control_hz,
                      *, origin_tick=0, quantized=True, return_to_away=True):
    """Applied finger references for completed ticks 1..N on the runner poll grid."""
    motion.reset()
    names = FINGER_JOINTS[finger]
    indices = [G20_JOINT_NAMES.index(name) for name in names]
    refs = np.empty((ticks, len(names)))
    channel = side + "_hand"
    previous_poll = -1
    for index in range(ticks):
        absolute_tick = origin_tick + index
        # runner.py polls at ceil(poll * PHYSICS_HZ / control_hz) and
        # applies the command before the next completed physics tick.
        poll = absolute_tick * control_hz // PHYSICS_HZ
        if poll != previous_poll:
            poll_tick = -(-poll * PHYSICS_HZ // control_hz)
            now = poll_tick / PHYSICS_HZ
            target, _, _ = finger_at(pose, steps, materialized, now)
            if not return_to_away and now >= steps[-1].end + step_ramp(steps[-1]):
                target = pose.q_hover
            targets = {**away, finger: target}
            command = hand_command(side, now, targets)
            if not quantized:
                joints = {name: float(value) for digit, joint_names in FINGER_JOINTS.items()
                          for name, value in zip(joint_names, targets[digit])}
                values = apply_mimic_joint_positions(side, [joints.get(name, 0.) for name in G20_JOINT_NAMES],
                                                    hand_model=motion.hand_model)
                command = replace(command, joint_positions=dict(zip(G20_JOINT_NAMES, values)), motor_positions=None)
            motion.accept([command])
            previous_poll = poll
        motion.advance_to(index * PHYSICS_DT, return_commands=False)
        refs[index] = motion.filtered[channel][indices]
    return refs


class FreeAutopilotSource:
    def __init__(self, spec, library, *, scene, decisions_path=None, control_hz, feedback=None,
                 stick_neutral=None):
        self.library = library
        self.feedback, self.signals = feedback, None
        self.task_definition = getattr(scene, "task", None)
        if self.task_definition is None:
            self.task_definition = json.loads((Path(__file__).parents[1] / "data/task.json").read_text())
        geometry = scene_geometry(spec, library)
        self.hands, self.arms, self.finger_poses = {}, {}, {}
        self.startup_home_fingers = {}
        for side, data in library.sides.items():
            arm = ArmModel(spec, side)
            hand = self.hands[side] = HandModel(spec, side)
            poses = {name: prepare_play_pose(arm, geometry, posture) for name, posture in data.postures.items()}
            self.arms[side] = StreamingArm(arm, data, poses, library.arm_speed_deg_s, library.settle_s,
                                           control_hz=control_hz)
            if self.arms[side].staging_fingers:
                home = dict(zip(G20_JOINT_NAMES, getattr(spec, side + "_hand").home_q, strict=True))
                self.startup_home_fingers[side] = {
                    finger: np.array([home[name] for name in names]) for finger, names in FINGER_JOINTS.items()
                }
            self.finger_poses[side] = {
                (name, entry): prepare_finger(geometry, hand, arm.hand_pose(poses[name].q), posture, entry)
                for name, posture in data.postures.items() for entry in posture.reach
                if library.primitives is None
                or library.primitives.get(side, name, entry).model != NO_EXECUTABLE_SCAFFOLD
            }
        self.log = DecisionLog(decisions_path)
        self.controller = QueueController(library, self.arms, control_hz, self.log.write, feedback=feedback,
                                          stick_neutral=stick_neutral)
        self.pending = []
        self.events, self.sequence = [], 0

    def deliver(self, cues, *, origin_s):
        if origin_s != 0.:
            raise ValueError("QTE origin must be zero")
        self.pending.extend(cues)

    def observe(self, observation):
        for index, side in enumerate(SIDES):
            if side in self.arms:
                self.arms[side].measured = np.asarray(observation.arm_q[index], float)
        if self.feedback is not None:
            self.signals = gamepad_signals(observation, self.task_definition)

    def _finger_targets(self, side, now):
        arm, library_side = self.arms[side], self.library.sides[side]
        targets = dict(library_side.postures[arm.away_posture].away)
        labels = []
        if arm.staging_fingers:
            return {finger: interpolate(q, np.asarray(targets[finger]), now, arm.startup_finger_s)
                    for finger, q in self.startup_home_fingers[side].items()}, labels
        if arm.state not in RESTING_STATES:
            return targets, labels
        adjust = getattr(self.feedback, "adjust", None)
        for job in self.controller.queues[side]:
            if job.timing is None or not job.timing.steps:
                continue
            timing = job.timing
            if now >= timing.first_start and job.first_contact is None:
                job.first_contact = timing.first_start
            if job.release_state is None and now >= timing.release:
                job.release = timing.release
            for entry in job.entries:
                finger = entry.finger
                if now >= timing.finger_free.get(finger, now):
                    continue
                steps = [step for step in timing.steps if step.finger == finger]
                pose = self.finger_poses[side][job.posture, entry]
                q, step, phase = finger_at(pose, steps, timing.materialized, now)
                if step is not None:
                    labels.append(f"{step.key}:{step.control}:{phase}")
                    if adjust is not None:
                        q = adjust(side, finger, step, phase, now, q.copy(), self.signals)
                targets[finger] = q
        return targets, labels

    def _hand_command(self, side, now, targets):
        return hand_command(side, now, targets)

    def poll(self, now):
        self.controller.tick(now, self.pending, signals=self.signals)
        self.pending.clear()
        commands = []
        for side, arm in self.arms.items():
            command = ArmCommand(side, tuple(float(value) for value in arm.target), now)
            self._emit(command, now, SOURCE)
            targets, labels = self._finger_targets(side, now)
            hand = self._hand_command(side, now, targets)
            frame = SOURCE + (f";steps={','.join(labels)}" if labels else "")
            self._emit(hand, now, frame)
            commands.extend((command, hand))
        return commands

    def _emit(self, command, now, frame):
        monotonic, wall = time.monotonic_ns(), time.time_ns()
        kind = "hand" if isinstance(command, HandCommand) else "arm"
        stamp = dict(sec=wall // 10**9, nanosec=wall % 10**9)
        self.events.append(dict(sequence=self.sequence, channel=f"{command.side}_{kind}",
                                received_monotonic_ns=monotonic, received_wall_time_ns=wall,
                                header=dict(stamp=stamp, frame_id=frame), raw=asdict(command),
                                converted_command=asdict(command), error=None, scheduled_sim_time_s=now,
                                source=SOURCE))
        self.sequence += 1

    def drain_events(self):
        events, self.events = self.events, []
        return events

    def finish(self, now):
        self.controller.finish()
        self.log.close()
