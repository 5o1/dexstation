"""Load and match the declared free-assignment posture library.

For the page's free controller, commit DEFAULT_LIBRARY and its matching
DEFAULT_PRIMITIVES together. Generate the timing table from that exact
library with the free_autopilot.plan --primitives option.
"""

from dataclasses import dataclass
from hashlib import sha256
import json
import math
from pathlib import Path

import numpy as np

from dexstation.contracts.versions import FREE_POSTURES_SCHEMA
from dexstation.control.joint_motion import load_profile

from ..benchmark.qte.score import _stick_band
from .constants import SETTLE_MOTION_DEG

SCHEMA = FREE_POSTURES_SCHEMA
DEFAULT_LIBRARY = Path(__file__).resolve().parents[1] / "assets/free_postures.json"
DEFAULT_PRIMITIVES = DEFAULT_LIBRARY.with_name("free_primitives.json")
SIDES = ("left", "right")
FINGERS = ("thumb", "index", "middle", "ring", "pinky")
CONTACTS = ("pad", "tip", "side")
STICKS = ("ls", "rs")
STICK_CONTROLS = (*STICKS, "l3", "r3")
TRIGGERS = ("lt", "rt")
PATH_ENDPOINT_TOLERANCE_RAD = 1e-3


def cue_state(cue):
    """Return the requested coordinates for diagnostics and older scaffolds."""
    if cue.control in STICKS:
        if cue.target_theta_rad is None or cue.target_r is None:
            return None
        degrees = math.degrees(cue.target_theta_rad) % 360
        return "tilt", degrees, cue.target_r
    return ("pull",) if cue.control in TRIGGERS else ("press",)


def parse_state(control, state):
    if control in STICKS and isinstance(state, str):
        kind, _, coordinates = state.partition(":")
        if kind == "tilt":
            try:
                degrees, radius = (float(value) for value in coordinates.split(":"))
                if 0. <= degrees < 360. and 0. < radius <= 1.:
                    return kind, int(degrees) if degrees.is_integer() else degrees, radius
            except ValueError:
                pass
    elif state == ("pull" if control in TRIGGERS else "press"):
        return (state,)
    raise ValueError(f"{control}: invalid state {state!r}")


def number(value, label):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{label}: expected a finite number")
    return float(value)


def vector(value, length, label):
    if not isinstance(value, list) or len(value) != length:
        raise ValueError(f"{label}: expected {length} values")
    return tuple(number(item, label) for item in value)


def arc_degrees(waypoints):
    return sum(math.degrees(max(abs(y - x) for x, y in zip(a, b)))
               for a, b in zip(waypoints, waypoints[1:]))


@dataclass(frozen=True)
class FingerWaypoint:
    label: str
    arm_q: tuple
    finger_q: tuple
    control: tuple


@dataclass(frozen=True)
class FingerPath:
    waypoints: tuple
    minimum_mm: float | tuple

    @property
    def landing(self):
        return self.waypoints[1] if self.waypoints[1].label == "land" else None


@dataclass(frozen=True)
class Reach:
    control: str
    state: tuple
    finger: str
    contact: str
    finger_q: tuple
    contact_point: tuple
    contact_normal: tuple
    margin: float
    path: FingerPath | None = None
    stick_style: str | None = None
    stick_equilibrium: tuple[float, float] | None = None

    def matches_cue(self, cue, state, neutral):
        if self.control != cue.control:
            return False
        if self.control not in STICKS:
            return self.state == state
        if state is None:
            return False
        if self.stick_equilibrium is None:
            # Entries without a certified equilibrium keep their exact state
            # lookup without expanding it to neighboring cue bands.
            error = math.remainder(math.radians(self.state[1]) - cue.target_theta_rad, math.tau)
            return abs(error) <= math.ulp(math.tau) and self.state[2] == cue.target_r
        if cue.eps_theta_rad is None:
            return False
        radius, direction = self.stick_equilibrium
        xy = radius * np.array([[math.cos(direction), math.sin(direction)]])
        band, _, _ = _stick_band(cue, xy, np.array([radius]), neutral)
        return bool(band[0])


@dataclass(frozen=True)
class Posture:
    id: str
    arm_q: tuple
    hand_in_gamepad: tuple
    direction: tuple
    lift_m: float
    away: dict
    reach: tuple

    def matches(self, control, state):
        return tuple(entry for entry in self.reach if (entry.control, entry.state) == (control, state))

    def matches_cue(self, cue, state, neutral=0.):
        return tuple(entry for entry in self.reach if entry.matches_cue(cue, state, neutral))


@dataclass(frozen=True)
class PathRecord:
    waypoints: tuple
    duration_s: float
    fingers_first: bool = False
    switch_model: dict | None = None


@dataclass(frozen=True)
class SideLibrary:
    neutral: str
    postures: dict
    switch_s: dict
    paths: dict
    arm_speed_deg_s: float

    def travel(self, origin, destination):
        return 0.0 if origin == destination else self.switch_s.get(origin, {}).get(destination)

    def stream_duration(self, origin, destination):
        path = self.paths.get((origin, destination))
        if path is not None:
            return path.duration_s
        # Older scaffolds can provide costs without storing the arm waypoints.
        points = self.postures[origin].arm_q, self.postures[destination].arm_q
        return arc_degrees(points) / self.arm_speed_deg_s


@dataclass(frozen=True)
class Library:
    path: Path | None
    sha256: str | None
    gamepad_root_pose: object
    arm_speed_deg_s: float
    settle_s: float
    sides: dict
    pending_sides: list
    primitives: object = None


def _finger_path(record, label, n, arm_q, away_q):
    label = f"{label}.path"
    if not isinstance(record, dict) or record.get("model") != "piecewise-joint-linear":
        raise ValueError(f"{label}: expected piecewise-joint-linear model")
    if record.get("certified") is not True:
        raise ValueError(f"{label}: path must be certified")
    if record.get("held") != "rest (away_fingers) for all other fingers":
        raise ValueError(f"{label}: other fingers must be held at rest")
    raw = record.get("waypoints")
    if not isinstance(raw, list) or any(not isinstance(item, dict) for item in raw):
        raise ValueError(f"{label}: expected waypoint objects")
    labels = tuple(item.get("label") for item in raw)
    if labels not in (("rest", "switch", "loaded"), ("rest", "land", "switch", "loaded")):
        raise ValueError(f"{label}: expected rest, optional land, switch, loaded in order")

    def coordinates(values, field):
        return tuple(sorted((key, number(value, f"{label}.{field}.{key}"))
                            for key, value in values.items()))

    waypoints = []
    for item in raw:
        name = item["label"]
        if not isinstance(item.get("control"), dict):
            raise ValueError(f"{label}.{name}.control: expected an object")
        waypoints.append(FingerWaypoint(
            name, vector(item.get("arm_q"), 7, f"{label}.{name}.arm_q"),
            vector(item.get("finger_q"), n, f"{label}.{name}.finger_q"),
            coordinates(item["control"], f"{name}.control")))
    rest = waypoints[0]
    if max(abs(a - b) for a, b in zip(rest.finger_q, away_q)) > 1e-6:
        raise ValueError(f"{label}: rest.finger_q differs from away_fingers")
    if max(abs(a - b) for a, b in zip(rest.arm_q, arm_q)) > PATH_ENDPOINT_TOLERANCE_RAD:
        raise ValueError(f"{label}: rest.arm_q differs from posture arm_q")
    minimum = record.get("minimum_mm")
    minimum = (coordinates(minimum, "minimum_mm") if isinstance(minimum, dict)
               else number(minimum, f"{label}.minimum_mm"))
    return FingerPath(tuple(waypoints), minimum)


def _stick_equilibrium(force_note, label):
    if isinstance(force_note, dict) and {"equilibrium_radius", "equilibrium_direction_deg"} <= force_note.keys():
        radius = number(force_note["equilibrium_radius"], f"{label}.equilibrium_radius")
        direction = number(force_note["equilibrium_direction_deg"], f"{label}.equilibrium_direction_deg")
        if not 0. <= radius <= 1.:
            raise ValueError(f"{label}: expected a normalized equilibrium radius")
        return radius, math.radians(direction)
    # Band matching uses only the library's certified equilibrium. Deriving
    # one from waypoint joints would need a second tilt-limit declaration.
    return None


def _reach(record, label, arm_q, away):
    finger, contact = record["finger"], record["contact"]
    if finger not in FINGERS or contact not in CONTACTS:
        raise ValueError(f"{label}: unknown finger {finger!r} or contact {contact!r}")
    for field in ("contact_point", "contact_normal"):
        if field not in record:
            raise ValueError(f"{label}: missing {field}")
    normal = vector(record["contact_normal"], 3, f"{label}.contact_normal")
    if not math.isclose(math.hypot(*normal), 1.0, abs_tol=1e-6):
        raise ValueError(f"{label}: contact_normal must have unit length")
    margins = [number(record[key], f"{label}.{key}") for key in ("clearance_mm", "false_press_margin_mm")
               if record.get(key) is not None]
    n = len(away[finger])
    path = _finger_path(record["path"], label, n, arm_q, away[finger]) if "path" in record else None
    force_note = record.get("force_note")
    style = force_note.get("style") if path is not None and isinstance(force_note, dict) else None
    control = record["control"]
    equilibrium = _stick_equilibrium(force_note, label) if control in STICKS else None
    return Reach(control, parse_state(control, record["state"]), finger, contact,
                 vector(record["finger_q"], n, f"{label}.finger_q"),
                 vector(record["contact_point"], 3, f"{label}.contact_point"), normal,
                 min(margins, default=-math.inf), path, "rim" if style == "rim" else None, equilibrium)


def _posture(record, side):
    name, approach = record["id"], record["approach"]
    label = f"{side}/{name}"
    if name == "home":
        raise ValueError(f"{label}: home is reserved")
    transform = record["hand_in_gamepad"]
    if len(transform) != 4:
        raise ValueError(f"{label}: hand_in_gamepad must be 4x4")
    direction = vector(approach["direction"], 3, f"{label}.direction")
    lift = number(approach["lift_m"], f"{label}.lift_m")
    if lift < 0 or (lift and not math.hypot(*direction)):
        raise ValueError(f"{label}: invalid approach")
    arm_q = vector(record["arm_q"], 7, f"{label}.arm_q")
    away = {finger: vector(approach["away_fingers"][finger], 4 if finger == "thumb" else 3,
                           f"{label}.away_fingers.{finger}") for finger in FINGERS}
    return Posture(name, arm_q,
                   tuple(vector(row, 4, f"{label}.hand_in_gamepad") for row in transform),
                   direction, lift, away,
                   tuple(_reach(entry, f"{label}/{entry['control']}/{entry['state']}", arm_q, away)
                         for entry in record["reach"]))


def _switch_model(record, label, settle_s):
    if "switch_model" not in record:
        return None
    model = record["switch_model"]
    if not isinstance(model, dict) or model.get("model") != "declared-drive-readiness":
        raise ValueError(f"{label}: invalid switch_model")
    expected = dict(deadband_deg=load_profile("station")["arm"]["deadband_deg"],
                    motion_tolerance_deg=SETTLE_MOTION_DEG, dwell_s=settle_s)
    for key, value in expected.items():
        if number(model.get(key), f"{label} switch_model.{key}") != value:
            raise ValueError(f"{label}: switch_model.{key} must match {value}")
    if number(model.get("command_hz"), f"{label} switch_model.command_hz") <= 0:
        raise ValueError(f"{label}: switch_model.command_hz must be positive")
    for key, value in (("require_target_deadband", False), ("skip_writer_held", True)):
        if model.get(key) is not value:
            raise ValueError(f"{label}: switch_model.{key} must match {str(value).lower()}")
    return dict(model)


def _path(record, label, start, end, speed, settle_s, *, from_home):
    fingers_first = record.get("fingers_first", False)
    if not isinstance(fingers_first, bool):
        raise ValueError(f"{label}: fingers_first must be a boolean")
    if fingers_first and not from_home:
        raise ValueError(f"{label}: fingers_first is only supported on home paths")
    points = tuple(vector(point, 7, label) for point in record["waypoints"])
    if len(points) < 2:
        raise ValueError(f"{label}: expected at least two waypoints")
    for endpoint, waypoint, arm_q in (("first", points[0], start), ("last", points[-1], end)):
        if arm_q is not None:
            error = max(abs(a - b) for a, b in zip(arm_q, waypoint))
            if error > PATH_ENDPOINT_TOLERANCE_RAD:
                raise ValueError(f"{label}: {endpoint} waypoint differs from arm_q by {error:.9g} rad")
    duration = number(record["duration_s"], f"{label}.duration_s")
    if not math.isclose(duration, arc_degrees(points) / speed, abs_tol=1e-6):
        raise ValueError(f"{label}: duration_s does not match arc at arm_speed_deg_s")
    return PathRecord(points, duration, fingers_first, _switch_model(record, label, settle_s))


def parse_library(document, *, path=None, digest=None):
    if document.get("schema") != SCHEMA:
        raise ValueError(f"expected posture library schema {SCHEMA}")
    speed = number(document["motion"]["arm_speed_deg_s"], "arm_speed_deg_s")
    settle = number(document["motion"]["settle_s"], "settle_s")
    if speed <= 0 or settle < 0:
        raise ValueError("arm speed must be positive and settle time nonnegative")
    sides, pending = {}, []
    for side in SIDES:
        record = document["sides"][side]
        if record.get("status") == "pending":
            pending.append(side)
            continue
        postures = {item["id"]: _posture(item, side) for item in record["postures"]}
        if len(postures) != len(record["postures"]):
            raise ValueError(f"{side}: duplicate posture id")
        neutral = record["neutral"]
        if neutral not in postures:
            raise ValueError(f"{side}: neutral {neutral!r} is not a posture")
        switches = {}
        raw_switches = record["switch_s"]
        origins = [*postures]
        if "home" in raw_switches:
            origins.append("home")
        for origin in origins:
            switches[origin] = {}
            values = raw_switches.get(origin, {})
            destinations = {neutral} if origin == "home" else postures.keys() - {origin}
            if origin in values and origin in postures:
                destinations.add(origin)
            for destination in destinations:
                label = f"{side} switch_s {origin}->{destination}"
                if destination not in values:
                    raise ValueError(f"missing {label}")
                value = values[destination]
                cost = None if value is None else number(value, label)
                if cost is not None and cost < 0.:
                    raise ValueError(f"{label}: ready cost must be nonnegative")
                switches[origin][destination] = cost
        paths = {}
        for origin, destinations in record.get("paths", {}).items():
            for destination, spec in destinations.items():
                label = f"{side} path {origin}->{destination}"
                if destination == origin and origin in postures:
                    # Keep readiness evidence on the diagonal when declared.
                    item = _path(spec, label, postures[origin].arm_q, postures[origin].arm_q,
                                 speed, settle, from_home=False)
                    if item.duration_s > 1e-9:
                        raise ValueError(f"{label}: a self path must have zero duration")
                    if item.switch_model is not None:
                        paths[origin, destination] = item
                    continue
                if (destination not in postures or origin not in postures.keys() | {"home"}
                        or (origin == "home" and destination != neutral)):
                    raise ValueError(f"{label}: invalid endpoints")
                start = None if origin == "home" else postures[origin].arm_q
                item = _path(spec, label, start, postures[destination].arm_q, speed, settle,
                             from_home=origin == "home")
                paths[origin, destination] = item
        sides[side] = SideLibrary(neutral, postures, switches, paths, speed)
    return Library(path, digest, document["gamepad_root_pose"], speed, settle, sides, pending)


def load_library(path):
    if isinstance(path, Library):
        return path
    path = Path(path).resolve()
    if not path.is_file():
        raise FileNotFoundError(f"free posture library is missing: {path}")
    data = path.read_bytes()
    return parse_library(json.loads(data), path=path, digest=sha256(data).hexdigest())
