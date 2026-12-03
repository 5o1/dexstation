"""Construct and stream the arm paths shared by runtime and startup prediction."""

from dataclasses import dataclass
import math

import numpy as np

from ..autopilot_ik import ArmModel, GamepadGeometry
from ..autopilot_source import _arc_length
from ..benchmark.qte.trials import PHYSICS_HZ, seconds
from dexstation.control.joint_motion import load_profile
from dexstation.model.spec import pose_to_matrix

from . import constants as c
from .library import PATH_ENDPOINT_TOLERANCE_RAD

RESTING_STATES = ("ready", "deflected")


def poll_at_or_after(deadline, control_hz):
    """Round a deadline to the first control poll on the physics clock."""
    rate = seconds(control_hz)
    tick = math.ceil(seconds(deadline) * PHYSICS_HZ)
    index = math.floor((tick - 1) * rate / PHYSICS_HZ) + 1
    return math.ceil(index * PHYSICS_HZ / rate) / PHYSICS_HZ


@dataclass(frozen=True)
class PlayPose:
    q: np.ndarray
    retreat: tuple

    @property
    def descent(self):
        return self.retreat[::-1] + (self.q,)


def prepare_posture(arm, geometry, name, arm_q, hand_in_gamepad, direction, lift_m):
    target = geometry.pose @ np.asarray(hand_in_gamepad)
    play = arm.solve(target, arm_q)

    def checked(result, phase):
        if result.error_m > c.PLAY_POSITION_TOLERANCE_M or result.angle_deg > c.PLAY_ANGLE_TOLERANCE_DEG:
            raise ValueError(f"{arm.side}/{name}: {phase} IK missed by "
                             f"{result.error_m * 1e3:.3f} mm, {result.angle_deg:.3f} deg")
        return result.q

    q = checked(play, "play")
    if not lift_m:
        return PlayPose(q, (q,) * c.APPROACH_STEPS)
    offset = geometry.direction(direction) * lift_m
    retreat = []
    for k in range(1, c.APPROACH_STEPS + 1):
        pose = target.copy()
        pose[:3, 3] += offset * k / c.APPROACH_STEPS
        q = checked(arm.solve(pose, q, iterations=c.APPROACH_IK_ITERATIONS), f"approach {k}")
        retreat.append(q)
    return PlayPose(play.q, tuple(retreat))


def prepare_play_pose(arm, geometry, posture):
    return prepare_posture(arm, geometry, posture.id, posture.arm_q, posture.hand_in_gamepad,
                           posture.direction, posture.lift_m)


def scene_geometry(spec, library):
    geometry = GamepadGeometry(spec)
    if not np.allclose(pose_to_matrix(library.gamepad_root_pose), geometry.pose, atol=c.GAMEPAD_POSE_ATOL):
        raise ValueError("free posture library was solved for a different gamepad pose")
    return geometry


@dataclass
class ArmPath:
    points: np.ndarray
    switch_deg: float
    stored: bool

    def __post_init__(self):
        self.arc = _arc_length(self.points)

    @property
    def length(self):
        return float(self.arc[-1])

    def point(self, arc):
        index = min(int(np.searchsorted(self.arc, arc, side="right")) - 1, len(self.points) - 2)
        a, b = self.points[index:index + 2]
        span = self.arc[index + 1] - self.arc[index]
        if not span:
            return a.copy()
        return a + ((arc - self.arc[index]) / span) * (b - a)

    def stream_arc(self, progress):
        remaining = (self.length - progress) / c.APPROACH_STEP_DEG
        return max(0., self.length - math.ceil(remaining - c.ARC_SNAP_EPSILON) * c.APPROACH_STEP_DEG)

    def reverse(self, current, current_arc):
        prefix = self.points[self.arc < current_arc]
        points = np.array([current, *prefix[::-1]]) if len(prefix) else np.array([current, current])
        switch = _arc_length(points)[-1] / 2 if self.stored else max(0., current_arc - self.switch_deg)
        return ArmPath(points, float(switch), self.stored)


def build_path(current, origin, destination, poses, stored):
    if stored is not None:
        points = np.array([current, *stored.waypoints[1:-1], poses[destination].q])
        return ArmPath(points, float(_arc_length(points)[-1]) / 2, True)
    retreat = () if origin == "home" else poses[origin].retreat
    points = np.array([current, *retreat, *poses[destination].descent])
    return ArmPath(points, float(_arc_length(points)[len(retreat) + 1]), False)


def startup_path(arm, side_library, poses):
    neutral = side_library.neutral
    stored = side_library.paths.get(("home", neutral))
    if stored is not None:
        error = float(np.max(np.abs(arm.home - stored.waypoints[0])))
        if error > PATH_ENDPOINT_TOLERANCE_RAD:
            raise ValueError(f"{arm.side}/home->{neutral}: first waypoint differs from home by {error:.9g} rad")
    return build_path(arm.home, "home", neutral, poses, stored)


def startup_finger_duration(side_library):
    """Return the finger-only phase before the stored home-to-neutral path."""
    path = side_library.paths.get(("home", side_library.neutral))
    return c.FINGERS_FIRST_S if path is not None and path.fingers_first else 0.


def fallback_startup_durations(spec, library, sides):
    geometry = scene_geometry(spec, library)
    result = {}
    for side in sides:
        side_library = library.sides[side]
        arm = ArmModel(spec, side)
        neutral = side_library.neutral
        poses = {neutral: prepare_play_pose(arm, geometry, side_library.postures[neutral])}
        result[side] = startup_path(arm, side_library, poses).length / library.arm_speed_deg_s
    return result


class StreamingArm:
    """Target arc follows the evaluator clock, while readiness uses measured settling."""

    def __init__(self, arm, side_library, poses, speed, settle_s, *, control_hz=None):
        self.side_library, self.poses, self.speed, self.settle_s = side_library, poses, speed, settle_s
        self.target = arm.home.copy()
        self.measured = arm.home.copy()
        self.away_posture = side_library.neutral
        self.deadband_deg = load_profile("station")["arm"]["deadband_deg"]
        self.control_hz = None if control_hz is None else seconds(control_hz)
        self.admitted_target_deg = np.rad2deg(self.target)
        self.admitted_at = self.after_admission = None
        self.last_tick = self.still_since = self.still_reference = None
        self.startup_finger_s = startup_finger_duration(side_library)
        self.staging_fingers = bool(self.startup_finger_s)
        self._start(startup_path(arm, side_library, poses), "home", side_library.neutral,
                    self.startup_finger_s, False)
        if self.side_library.switch_s.get("home", {}).get(side_library.neutral, 0.) is None:
            self.state, self.staging_fingers = "unavailable", False

    def _start(self, path, origin, destination, now, returning):
        self.path, self.origin, self.posture, self.move_start = path, origin, destination, now
        self.returning, self.state, self.progress, self.target_arc = returning, "moving", 0., 0.
        self.ready_at = None
        self.deflection_deg = None
        self.writer_held = self._future_admission(now) is None
        if self.writer_held and not self.staging_fingers:
            self.state = "settle"
            self._classify(now)

    @property
    def move_end(self):
        return self._stream_start() + self.path.length / self.speed

    @property
    def travel_elapsed(self):
        return self.target_arc / self.speed

    def switch(self, destination, now, *, returning=False):
        origin = self.posture
        path = build_path(self.target, origin, destination, self.poses,
                          self.side_library.paths.get((origin, destination)))
        self._start(path, origin, destination, now, returning)

    def reverse(self, now):
        self._start(self.path.reverse(self.target, self.target_arc), self.posture, self.origin, now, False)

    def _next_poll(self, now):
        index = math.floor(seconds(now) * self.control_hz) + 1
        return math.ceil(index * PHYSICS_HZ / self.control_hz) / PHYSICS_HZ

    def _stream_start(self):
        if self.staging_fingers and self.control_hz is not None:
            return poll_at_or_after(self.move_start, self.control_hz)
        return self.move_start

    def _future_admission(self, now):
        """Find the last goal change the remaining snapped stream would admit."""
        path = self.path
        now = max(now, self._stream_start())
        last_at, accepted = None, self.admitted_target_deg
        if self.control_hz is None:
            # Direct arm callers without a scheduler can emit any snap.
            count = math.ceil((path.length - self.target_arc) / c.APPROACH_STEP_DEG - c.ARC_SNAP_EPSILON)
            targets = ((now + max(0., arc - self.progress) / self.speed, arc)
                       for arc in (path.length - i * c.APPROACH_STEP_DEG for i in reversed(range(count))))
        else:
            def scheduled_targets():
                poll, progress = now, self.progress
                while progress < path.length:
                    next_poll = self._next_poll(poll)
                    progress = path.length if next_poll >= self.move_end else min(
                        path.length, progress + (next_poll - poll) * self.speed)
                    yield next_poll, path.stream_arc(progress)
                    poll = next_poll

            targets = scheduled_targets()
        last_arc = self.target_arc
        for poll, arc in targets:
            if arc == last_arc:
                continue
            last_arc = arc
            target = np.rad2deg(path.point(arc))
            if np.max(np.abs(target - accepted)) >= self.deadband_deg:
                last_at, accepted = poll, target
        return last_at

    def _observe_stillness(self, now):
        if self.still_reference is None:
            self.still_reference = self.measured.copy()
        motion = np.max(np.abs(np.rad2deg(self.measured - self.still_reference)))
        if motion > c.SETTLE_MOTION_DEG:
            self.still_reference = self.measured.copy()
            self.still_since = None
        elif self.still_since is None:
            self.still_since = now
        if self.admitted_at is not None and self.after_admission is None and now > self.admitted_at:
            self.after_admission = now

    def _classify(self, now):
        if self.still_since is None or (self.admitted_at is not None and self.after_admission is None):
            return
        start = self.still_since if self.after_admission is None else max(self.still_since, self.after_admission)
        if seconds(now) >= seconds(start) + seconds(self.settle_s):
            if self.state == "moving" and self._future_admission(now) is not None:
                return
            offset = np.rad2deg(self.measured - self.path.points[-1])
            self.deflection_deg = tuple(offset.tolist())
            self.state = "ready" if np.max(np.abs(offset)) <= self.deadband_deg else "deflected"
            self.ready_at = now

    def advance(self, now):
        dt = 0. if self.last_tick is None else now - self.last_tick
        self.last_tick = now
        self._observe_stillness(now)
        if self.state == "unavailable":
            return
        if self.staging_fingers:
            if now < self.move_start:
                return
            # This poll sends the final away pose with the arm still home.
            self.staging_fingers, self.move_start, dt = False, now, 0.
            self.writer_held = self._future_admission(now) is None
            self.state = "settle" if self.writer_held else "moving"
        if self.progress < self.path.length:
            self.progress = self.path.length if now >= self.move_end else min(
                self.path.length, self.progress + self.speed * dt)
            self.target_arc = self.path.stream_arc(self.progress)
            self.target = self.path.point(self.target_arc)
            if self.progress >= self.path.switch_deg:
                self.away_posture = self.posture
            degrees = np.rad2deg(self.target)
            if np.max(np.abs(degrees - self.admitted_target_deg)) >= self.deadband_deg:
                self.admitted_target_deg = degrees
                self.admitted_at, self.after_admission = now, None
        if self.state == "moving" and self.progress >= self.path.length:
            self.state = "settle"
        if self.state not in RESTING_STATES:
            self._classify(now)

    def predicted_ready(self, now):
        if self.state in RESTING_STATES:
            return self.ready_at
        if self.state == "unavailable":
            return None
        future = self._future_admission(now)
        if future is not None or (self.admitted_at is not None and self.after_admission is None):
            last = self.admitted_at if future is None else future
            after = self._next_poll(last) if self.control_hz is not None else last
        else:
            after = self.after_admission
        still = self.still_since
        if still is None:
            still = self._next_poll(now) if self.last_tick is not None and self.control_hz is not None else now
        start = still if after is None else max(still, after)
        deadline = seconds(start) + seconds(self.settle_s)
        ready = float(deadline) if self.control_hz is None else poll_at_or_after(deadline, self.control_hz)
        if self.staging_fingers:
            ready = max(ready, self._stream_start())
        return max(now, ready)
