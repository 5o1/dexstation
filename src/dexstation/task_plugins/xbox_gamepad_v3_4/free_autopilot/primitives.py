"""Generate and read ramp certificates for the free-assignment posture library."""

from dataclasses import dataclass
from hashlib import sha256
import json
from pathlib import Path

from dexstation.contracts.versions import FREE_PRIMITIVES_SCHEMA

from ..benchmark.qte.trials import PHYSICS_DT
from .library import STICK_CONTROLS, number

MIN_RAMP_TICKS = 1
MAX_RAMP_TICKS = 200
HOLD_TICKS = 250
MODEL = "M5 backward Euler with M2 arm compliance and M4 moving witnesses"
SCAFFOLD = "none (scaffold)"
NO_FEASIBLE_RAMP = "no_feasible_ramp"


@dataclass(frozen=True)
class Primitive:
    ramp_s: float | None
    closure_delay_s: float | None
    fall_delay_s: float | None
    model: str


@dataclass(frozen=True)
class PrimitiveTable:
    path: Path
    sha256: str
    entries: dict

    def get(self, side, posture, entry):
        return self.entries[entry_key(side, posture, entry)]


def entry_key(side, posture, entry):
    # IDs may contain punctuation, so use a JSON-encoded tuple as the key.
    state = ":".join(map(str, entry.state))
    return json.dumps([side, posture, entry.control, state, entry.finger, entry.contact], separators=(",", ":"))


def reach_entries(library):
    for side, record in library.sides.items():
        for posture in record.postures.values():
            for entry in posture.reach:
                yield side, posture, entry


def load_primitives(path, library):
    path = Path(path).resolve()
    data = path.read_bytes()
    record = json.loads(data)
    if record.get("schema") != FREE_PRIMITIVES_SCHEMA:
        raise ValueError(f"expected primitive schema {FREE_PRIMITIVES_SCHEMA}")
    if record.get("library_sha256") != library.sha256:
        raise ValueError("primitive table was generated for a different posture library")
    entries = {}
    for side, posture, entry in reach_entries(library):
        key = entry_key(side, posture.id, entry)
        row = record["entries"].get(key)
        if row is None:
            raise ValueError(f"primitive table is missing entry {key}")
        if entry.control in STICK_CONTROLS:
            if row["model"] != SCAFFOLD:
                raise ValueError(f"{key}: expected a stick scaffold")
            entries[key] = Primitive(None, None, None, SCAFFOLD)
        elif row["model"] == MODEL and row.get("status") == NO_FEASIBLE_RAMP:
            entries[key] = Primitive(None, None, None, NO_FEASIBLE_RAMP)
        elif row["model"] == MODEL and row.get("status") == "feasible":
            try:
                ramp = number(row["ramp_s"], f"{key} ramp_s")
                delay = number(row["closure_delay_s"], f"{key} closure_delay_s")
                fall = row["fall_delay_s"]
                if fall is not None:
                    fall = number(fall, f"{key} fall_delay_s")
            except KeyError as error:
                raise ValueError(f"{key}: feasible primitive is incomplete") from error
            if not (MIN_RAMP_TICKS * PHYSICS_DT <= ramp <= MAX_RAMP_TICKS * PHYSICS_DT
                    and 0. < delay <= ramp + HOLD_TICKS * PHYSICS_DT
                    and (fall is None or fall >= 0.)):
                raise ValueError(f"{key}: invalid primitive duration")
            entries[key] = Primitive(ramp, delay, fall, MODEL)
        else:
            raise ValueError(f"{key}: invalid primitive status")
    if entries.keys() != record["entries"].keys():
        raise ValueError("primitive table contains entries absent from the posture library")
    return PrimitiveTable(path, sha256(data).hexdigest(), entries)


def bisect_first_true(predicate, low, high):
    """Return the smallest passing integer visited within a false/true bracket."""
    while high - low > 1:
        middle = (low + high) // 2
        if predicate(middle):
            high = middle
        else:
            low = middle
    return high


def select_ramp(predicate):
    """The 200 ms gate applies even when the 1 ms endpoint is feasible."""
    if not predicate(MAX_RAMP_TICKS):
        return None, "predicate failed at 200 ms"
    if predicate(MIN_RAMP_TICKS):
        return MIN_RAMP_TICKS, "feasible at the lower bound"
    return bisect_first_true(predicate, MIN_RAMP_TICKS, MAX_RAMP_TICKS), "smallest evaluated passing ramp"


def solve_primitive(model, finger_pose, bounce_threshold, *, motion, side, entry, away, control_hz):
    import numpy as np

    from .constants import TRANSIT_S
    from .planner import ScheduledStep
    from .source import finger_references

    start_tick = round(TRANSIT_S / PHYSICS_DT)
    rows = {}

    def predicate(ramp_ticks):
        ramp = ramp_ticks * PHYSICS_DT
        end_tick = start_tick + ramp_ticks + HOLD_TICKS
        step = ScheduledStep(0, 0, entry.control, side, entry.finger, "press",
                             TRANSIT_S, end_tick * PHYSICS_DT, ramp_s=ramp)
        ticks = end_tick + ramp_ticks + HOLD_TICKS
        references = finger_references(motion, side, entry.finger, away, finger_pose, (step,), 0.,
                                      ticks, control_hz)
        # Start at the first applied away command. The model propagates
        # away-to-hover transit and the physical state into the press.
        q = np.r_[model.robot_q[:model.arm_dofs], references[0], model.equilibrium()]
        trace = model.evaluate(
            lambda t: references[round(t / PHYSICS_DT) - 1], ticks, initial_state=(q, np.zeros_like(q)),
        )
        held = trace.first_rise_tick is not None and start_tick < trace.first_rise_tick <= end_tick
        if held:
            held = all(trace.travel[trace.first_rise_tick:end_tick + 1] >= model.off)
        feasible = len(trace.rises) == 1 and held and trace.approach_speed_m_s < bounce_threshold
        rows[ramp_ticks] = dict(
            ramp_ticks=ramp_ticks, predicate=feasible, held=held,
            rises=[tick - start_tick for tick in trace.rises], falls=[tick - start_tick for tick in trace.falls],
            peak_travel=float(trace.travel.max()), peak_force_n=trace.peak_force_n,
            approach_speed_m_s=trace.approach_speed_m_s,
        )
        return feasible

    # A componentwise order cannot be carried through inertial cross-terms,
    # changing contact normals, stick/slip changes, and relay guards. No
    # family-wide order certificate applies to these models. Rulings 3 and 4
    # permit bisection while recording the missing minimality certificate.
    ramp_ticks, reason = select_ramp(predicate)
    trace = list(rows.values())
    if ramp_ticks is None:
        return dict(model=MODEL, status=NO_FEASIBLE_RAMP, reason=reason, ramp_s=None,
                    minimality=None, largest_failing_ramp_s=None,
                    closure_delay_s=None, fall_delay_s=None, rises=[], peak_force_n=None,
                    approach_speed_m_s=None, predicate_trace=trace)
    row = rows[ramp_ticks]
    after = ramp_ticks + HOLD_TICKS
    fall = next((tick - after for tick in row["falls"] if tick >= after), None)
    largest_failure = max((tick for tick, item in rows.items() if tick < ramp_ticks and not item["predicate"]),
                          default=None)
    return dict(model=MODEL, status="feasible", reason=reason, ramp_s=ramp_ticks * PHYSICS_DT,
                minimality="certified" if ramp_ticks == MIN_RAMP_TICKS else "uncertified",
                largest_failing_ramp_s=None if largest_failure is None else largest_failure * PHYSICS_DT,
                closure_delay_s=row["rises"][0] * PHYSICS_DT,
                fall_delay_s=None if fall is None else fall * PHYSICS_DT, rises=row["rises"],
                peak_force_n=row["peak_force_n"], approach_speed_m_s=row["approach_speed_m_s"],
                predicate_trace=trace)


def write_primitives(path, contact_scene, library, *, control_hz):
    from ..autopilot_ik import ArmModel, HandModel
    from .motion import prepare_play_pose, scene_geometry
    from .source import prepare_finger

    spec = contact_scene.spec
    geometry = scene_geometry(spec, library)
    entries = {}
    for side, record in library.sides.items():
        arm, hand = ArmModel(spec, side), HandModel(spec, side)
        for posture in record.postures.values():
            playable = [entry for entry in posture.reach if entry.control not in STICK_CONTROLS]
            if playable:
                play_q = prepare_play_pose(arm, geometry, posture).q
            for entry in posture.reach:
                key = entry_key(side, posture.id, entry)
                if key in entries:
                    raise ValueError(f"duplicate primitive key {key}")
                if entry.control in STICK_CONTROLS:
                    entries[key] = dict(model=SCAFFOLD, minimality=None, largest_failing_ramp_s=None)
                    continue
                try:
                    pose = prepare_finger(geometry, hand, arm.hand_pose(play_q), posture, entry)
                    model = contact_scene.predictor(side, play_q, entry, pose.q_hover, posture.away)
                    entries[key] = solve_primitive(model, pose, contact_scene.bounce_threshold,
                                                   motion=contact_scene.motion, side=side, entry=entry,
                                                   away=posture.away, control_hz=control_hz)
                except ValueError as error:
                    raise ValueError(f"{key}: {error}") from error
    record = dict(schema=FREE_PRIMITIVES_SCHEMA, library_sha256=library.sha256, model=MODEL,
                  parameter_sources=contact_scene.parameter_sources,
                  certification_hold_s=HOLD_TICKS * PHYSICS_DT, control_hz=control_hz,
                  command_model="poll-grid whole-SDK-unit G20 command, JointMotion decoding, modeled away transit",
                  entries=entries)
    Path(path).write_text(json.dumps(record, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    return load_primitives(path, library)
