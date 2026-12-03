"""Generate and read ramp certificates for the free-assignment posture library."""

from dataclasses import dataclass
from hashlib import sha256
import json
import math
from pathlib import Path

from dexstation.contracts.versions import FREE_PRIMITIVES_SCHEMA, FREE_PRIMITIVES_TIMING_SCHEMA

from ..benchmark.qte.trials import PHYSICS_DT, PHYSICS_HZ, read_period
from .library import STICK_CONTROLS, number

MIN_RAMP_TICKS = 1
MAX_RAMP_TICKS = 200
HOLD_TICKS = 250
MODEL = "M5 backward Euler with M2 arm compliance and M4 moving witnesses"
SCAFFOLD = "none (scaffold)"
NO_FEASIBLE_RAMP = "no_feasible_ramp"
NO_VALIDATED_OPENING = "no_validated_opening"
NO_EXECUTABLE_SCAFFOLD = "no_executable_scaffold"


@dataclass(frozen=True)
class Primitive:
    ramp_s: float | None
    closure_delay_s: float | None
    fall_delay_s: float | None
    model: str
    trains: dict | None = None
    reason: str | None = None

    @property
    def exclusion_reason(self):
        if self.model in (NO_FEASIBLE_RAMP, NO_VALIDATED_OPENING, NO_EXECUTABLE_SCAFFOLD):
            return self.reason or self.model
        return None


@dataclass(frozen=True)
class PressTrain:
    closure_delay_s: float
    opening_delay_s: float
    cycle_min_s: float
    first_opening_delay_s: float | None = None
    phase_ticks: int = 1


def press_duration(ramp, closure, high):
    return max(ramp, closure + high)


def release_duration(ramp, opening, low):
    return max(ramp, opening + low)


@dataclass(frozen=True)
class PrimitiveTable:
    path: Path
    sha256: str
    entries: dict
    timed: bool = False
    control_hz: int | None = None

    def get(self, side, posture, entry):
        return self.entries[entry_key(side, posture, entry)]

    @property
    def excluded_entries(self):
        return {key: reason for key, entry in self.entries.items()
                if (reason := entry.exclusion_reason) is not None}


def entry_key(side, posture, entry):
    # IDs may contain punctuation, so use a JSON-encoded tuple as the key.
    state = ":".join(map(str, entry.state))
    return json.dumps([side, posture, entry.control, state, entry.finger, entry.contact], separators=(",", ":"))


def reach_entries(library):
    for side, record in library.sides.items():
        for posture in record.postures.values():
            for entry in posture.reach:
                yield side, posture, entry


def primitive_basis(library):
    return {entry_key(side, posture.id, entry): "certified-path" if entry.path is not None else "scaffold"
            for side, posture, entry in reach_entries(library)}


def load_primitives(path, library):
    path = Path(path).resolve()
    data = path.read_bytes()
    record = json.loads(data)
    schema = record.get("schema")
    if schema not in (FREE_PRIMITIVES_SCHEMA, FREE_PRIMITIVES_TIMING_SCHEMA):
        raise ValueError(f"expected primitive schema {FREE_PRIMITIVES_TIMING_SCHEMA}")
    if record.get("library_sha256") != library.sha256:
        raise ValueError("primitive table was generated for a different posture library")
    entries = {}
    for side, posture, entry in reach_entries(library):
        key = entry_key(side, posture.id, entry)
        row = record["entries"].get(key)
        if row is None:
            raise ValueError(f"primitive table is missing entry {key}")
        if row.get("status") == NO_EXECUTABLE_SCAFFOLD:
            if entry.path is not None:
                raise ValueError(f"{key}: certified path cannot be excluded as a scaffold IK miss")
            expected = SCAFFOLD if entry.control in STICK_CONTROLS else MODEL
            reason = row.get("reason")
            if row["model"] != expected or not isinstance(reason, str) or not reason:
                raise ValueError(f"{key}: excluded scaffold entry requires its model and IK failure reason")
            entries[key] = Primitive(None, None, None, NO_EXECUTABLE_SCAFFOLD, reason=reason)
        elif entry.control in STICK_CONTROLS:
            if row["model"] != SCAFFOLD:
                raise ValueError(f"{key}: expected a stick scaffold")
            entries[key] = Primitive(None, None, None, SCAFFOLD)
        elif row["model"] == MODEL and row.get("status") in (NO_FEASIBLE_RAMP, NO_VALIDATED_OPENING):
            entries[key] = Primitive(None, None, None, row["status"], reason=row.get("reason"))
        elif row["model"] == MODEL and row.get("status") == "feasible":
            try:
                ramp = number(row["ramp_s"], f"{key} ramp_s")
                delay = number(row["closure_delay_s"], f"{key} closure_delay_s")
                fall = row["opening_delay_s" if schema == FREE_PRIMITIVES_TIMING_SCHEMA else "fall_delay_s"]
                if fall is not None:
                    fall = number(fall, f"{key} fall_delay_s")
            except KeyError as error:
                raise ValueError(f"{key}: feasible primitive is incomplete") from error
            if not (MIN_RAMP_TICKS * PHYSICS_DT <= ramp <= MAX_RAMP_TICKS * PHYSICS_DT
                    and 0. < delay <= ramp + HOLD_TICKS * PHYSICS_DT
                    and (fall is None or fall >= 0.)):
                raise ValueError(f"{key}: invalid primitive duration")
            trains = None
            if schema == FREE_PRIMITIVES_TIMING_SCHEMA:
                if fall is None:
                    raise ValueError(f"{key}: modeled press requires an opening delay")
                trains = {}
                for samples, train in row["press_trains"].items():
                    if train["status"] == "verified":
                        read = int(samples)
                        closing, opening, period = (number(train[field], f"{key} {field}") for field in
                                                    ("closure_delay_s", "opening_delay_s", "cycle_min_s"))
                        if min(closing, opening, read) <= 0 or period + 1e-12 < (
                                press_duration(ramp, closing, read * PHYSICS_DT)
                                + release_duration(ramp, opening, read * PHYSICS_DT)):
                            raise ValueError(f"{key}: invalid press-train timing")
                        first_opening = train.get("first_opening_delay_s")
                        if first_opening is not None:
                            first_opening = number(first_opening, f"{key} first_opening_delay_s")
                            if first_opening <= 0.:
                                raise ValueError(f"{key}: invalid first opening delay")
                        phase = train.get("phase_ticks", 1)
                        if not isinstance(phase, int) or isinstance(phase, bool) or phase < 1:
                            raise ValueError(f"{key}: invalid press-train phase")
                        trains[read] = PressTrain(closing, opening, period, first_opening, phase)
            entries[key] = Primitive(ramp, delay, fall, MODEL, trains)
        else:
            raise ValueError(f"{key}: invalid primitive status")
    if entries.keys() != record["entries"].keys():
        raise ValueError("primitive table contains entries absent from the posture library")
    return PrimitiveTable(path, sha256(data).hexdigest(), entries, schema == FREE_PRIMITIVES_TIMING_SCHEMA,
                          record.get("control_hz"))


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


def solve_press_train(model, pose, row, samples, *, motion, side, entry, away, control_hz):
    """Solve and verify a finite train using the observed edges to update its timing."""
    import numpy as np

    from .constants import TRANSIT_S
    from .planner import ScheduledStep
    from .source import finger_references

    ramp = round(row["ramp_s"] * PHYSICS_HZ)
    first_close = round(row["closure_delay_s"] * PHYSICS_HZ)
    first_open = round(row["opening_delay_s"] * PHYSICS_HZ)
    first_start = round(TRANSIT_S * PHYSICS_HZ)
    count = 8
    records = []
    phase_ticks = PHYSICS_HZ // math.gcd(PHYSICS_HZ, control_hz)

    def period(closing, opening, phase):
        duration = press_duration(ramp, closing, samples) + release_duration(ramp, opening, samples)
        return -(-duration // phase) * phase

    def certify(phase):
        measured_first_opening = first_open
        closing, opening = first_close, first_open
        # Keep the released finger at hover between pulses. The away transit
        # is identical to runtime through the first press.
        for _ in range(count):
            starts, releases = [], []
            start = first_start
            for index in range(count):
                starts.append(start)
                end = start + press_duration(ramp, first_close if index == 0 else closing, samples)
                releases.append(end)
                start += period(first_close if index == 0 else closing,
                                measured_first_opening if index == 0 else opening, phase)
            steps = tuple(ScheduledStep(0, i, entry.control, side, entry.finger, "press",
                                        a / PHYSICS_HZ, b / PHYSICS_HZ, ramp_s=row["ramp_s"])
                          for i, (a, b) in enumerate(zip(starts, releases)))
            references = finger_references(motion, side, entry.finger, away, pose, steps, 0., start,
                                           control_hz, return_to_away=False)
            q = np.r_[model.robot_q[:model.arm_dofs], references[0], model.equilibrium()]
            trace = model.evaluate(lambda t: references[round(t * PHYSICS_HZ) - 1], start,
                                   initial_state=(q, np.zeros_like(q)))
            records.append(dict(phase_ticks=phase, starts=starts, release_commands=releases, rises=list(trace.rises),
                                falls=list(trace.falls)))
            if len(trace.rises) != count or len(trace.falls) != count:
                break
            rises, falls = trace.rises, trace.falls
            if any(not a < rise < fall <= following or fall <= b for a, rise, b, fall, following in
                   zip(starts, rises, releases, falls, (*starts[1:], start))):
                break
            new_closing = max(closing, *(rise - a for a, rise in zip(starts[1:], rises[1:])))
            new_opening = max(opening, *(fall - b for b, fall in zip(releases[1:], falls[1:])))
            new_first_opening = max(measured_first_opening, falls[0] - releases[0])
            if (new_closing, new_opening, new_first_opening) != (closing, opening, measured_first_opening):
                closing, opening, measured_first_opening = new_closing, new_opening, new_first_opening
                continue
            if (any(fall - rise < samples for rise, fall in zip(rises, falls))
                    or any(rise - fall < samples for rise, fall in zip(rises[1:], falls))
                    or any(rise - fall < samples for rise, fall in zip(starts[1:], falls))):
                break
            return dict(status="verified", closure_delay_s=closing * PHYSICS_DT, opening_delay_s=opening * PHYSICS_DT,
                        first_opening_delay_s=measured_first_opening * PHYSICS_DT,
                        cycle_min_s=period(closing, opening, phase) * PHYSICS_DT,
                        phase_ticks=phase, trace=records)
        return None

    result = certify(1)
    if result is None and phase_ticks > 1:
        # Align starts to a repeating phase of the exact runner poll grid.
        # This is a derived cadence, not a sweep of arbitrary padding.
        result = certify(phase_ticks)
    if result is not None:
        return result
    return dict(status="unverified", closure_delay_s=None, opening_delay_s=None, cycle_min_s=None,
                trace=records)


def write_primitives(path, contact_scene, library, *, read_periods, control_hz):
    from ..autopilot_ik import ArmModel, HandModel
    from .motion import prepare_play_pose, scene_geometry
    from .source import FingerIKError, prepare_finger

    spec = contact_scene.spec
    geometry = scene_geometry(spec, library)
    read_samples = tuple(dict.fromkeys(math.ceil(read_period(period) * PHYSICS_HZ)
                                       for period in read_periods))
    entries = {}
    for side, record in library.sides.items():
        arm, hand = ArmModel(spec, side), HandModel(spec, side)
        for posture in record.postures.values():
            if not posture.reach:
                continue
            play_q = prepare_play_pose(arm, geometry, posture).q
            palm = arm.hand_pose(play_q)
            for entry in posture.reach:
                key = entry_key(side, posture.id, entry)
                if key in entries:
                    raise ValueError(f"duplicate primitive key {key}")
                stick = entry.control in STICK_CONTROLS
                try:
                    pose = prepare_finger(geometry, hand, palm, posture, entry)
                except FingerIKError as error:
                    entries[key] = dict(model=SCAFFOLD if stick else MODEL,
                                        status=NO_EXECUTABLE_SCAFFOLD, reason=str(error))
                    continue
                if stick:
                    entries[key] = dict(model=SCAFFOLD, minimality=None, largest_failing_ramp_s=None)
                    continue
                try:
                    model = contact_scene.predictor(side, play_q, entry, pose.q_hover, posture.away)
                    options = dict(motion=contact_scene.motion, side=side, entry=entry,
                                   away=posture.away, control_hz=control_hz)
                    row = solve_primitive(model, pose, contact_scene.bounce_threshold, **options)
                    if row["status"] == "feasible" and row["fall_delay_s"] is not None:
                        row["opening_delay_s"] = row["fall_delay_s"]
                        row["press_trains"] = {
                            str(samples): solve_press_train(model, pose, row, samples, **options)
                            for samples in read_samples
                        }
                    elif row["status"] == "feasible":
                        row.update(status=NO_VALIDATED_OPENING, reason="opening was not observed")
                    entries[key] = row
                except ValueError as error:
                    raise ValueError(f"{key}: {error}") from error
    record = dict(schema=FREE_PRIMITIVES_TIMING_SCHEMA, library_sha256=library.sha256, model=MODEL,
                  parameter_sources=contact_scene.parameter_sources,
                  certification_hold_s=HOLD_TICKS * PHYSICS_DT, control_hz=control_hz,
                  command_model="poll-grid whole-SDK-unit G20 command, JointMotion decoding, modeled away transit",
                  entries=entries)
    Path(path).write_text(json.dumps(record, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    return load_primitives(path, library)
